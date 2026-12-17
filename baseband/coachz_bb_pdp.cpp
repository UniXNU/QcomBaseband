// SPDX-License-Identifier: BSD-2-Clause
// Included by coachz_baseband.cpp. XNU's raw-IP KPI joins the IPA QMAP backend
// with Skywalk flowswitch support (init.flags = 0, pre_enqueue/start, batched TX).
// CommCenter owns WDS and address configuration; this layer never dials or invents addresses.
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/kpi_mbuf.h>
#include <net/if.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/kpi_protocol.h>
extern "C" {
#include <net/bpf.h>
}
#include <netinet/in.h>
#include "qcom_nas_ims_pref.h"

extern "C" int coachz_modem_data_send(uint32_t, const uint8_t *, uint32_t);
extern "C" void coachz_modem_data_receiver(void (*)(uint32_t, const uint8_t *, uint32_t, uint32_t));
extern "C" __attribute__((weak)) void coachz_modem_data_kick(void);

namespace {
/* BSD owns queuing and congestion feedback. The modem owner thread dequeues
 * batches via ifnet_dequeue_multi and retains unsubmitted packets on EBUSY. */
constexpr uint32_t kBbPdpQueueLimit = 128u;
constexpr uint32_t kBbPdpTxBatch = 16u;
struct bb_pdp_if {
  ifnet_t ifp;
  mbuf_t pending[kBbPdpTxBatch];
  uint32_t count, families, blocked;
  uint64_t tx, rx, dropped, busy, batches, bytes_out, bytes_in;
  uint8_t dad_addrs[4][16];
  uint8_t dad_prefixes[4];
  uint32_t dad_count;
  uint64_t dad_last_ms;
};
static bb_pdp_if bb_pdp_ifaces[CBP_INTERFACES];
static IOLock *bb_pdp_lock;
static uint32_t bb_pdp_initialized, bb_pdp_next;
static uint8_t bb_pdp_tx_data[kBbPdpTxBatch][CBP_MTU];

static errno_t bb_pdp_demux(ifnet_t, mbuf_t m, char *, protocol_family_t *family)
{
  uint8_t first;
  if (mbuf_copydata(m, 0, 1, &first)) return ENOENT;
  *family = first >> 4 == 4 ? PF_INET : first >> 4 == 6 ? PF_INET6 : 0;
  return *family ? 0 : EPROTONOSUPPORT;
}
static errno_t bb_pdp_add_proto(ifnet_t, protocol_family_t f, const ifnet_demux_desc *, uint32_t)
{ return f == PF_INET || f == PF_INET6 ? 0 : EPROTONOSUPPORT; }
static errno_t bb_pdp_del_proto(ifnet_t, protocol_family_t) { return 0; }
static errno_t bb_pdp_input(ifnet_t ifp, protocol_family_t f, mbuf_t m, char *)
{
  if (proto_input(f, m)) { mbuf_freem(m); ifnet_stat_increment_in(ifp, 0, 0, 1); }
  return 0;
}
static errno_t bb_pdp_pre_output(ifnet_t, protocol_family_t, mbuf_t *, const sockaddr *, void *, char *, char *)
{ return 0; }  // raw IP: no link header, software checksums, no advertised offloads
static errno_t bb_pdp_plumb(ifnet_t ifp, protocol_family_t f)
{
  if (f != PF_INET && f != PF_INET6) return EPROTONOSUPPORT;
  ifnet_attach_proto_param proto = {};
  proto.input = bb_pdp_input;
  proto.pre_output = bb_pdp_pre_output;
  const errno_t err = ifnet_attach_protocol(ifp, f, &proto);
  return err == EEXIST ? 0 : err;
}
static void bb_pdp_unplumb(ifnet_t ifp, protocol_family_t f)
{
  (void)ifnet_detach_protocol(ifp, f);
}
static errno_t bb_pdp_ioctl(ifnet_t ifp, unsigned long cmd, void *data)
{
  switch (cmd) {
    case SIOCGIFDEVMTU: {
      auto *ifr = static_cast<ifreq *>(data);
      ifr->ifr_devmtu.ifdm_current = ifnet_mtu(ifp);
      ifr->ifr_devmtu.ifdm_min = 1280;
      ifr->ifr_devmtu.ifdm_max = CBP_MTU;
      return 0;
    }
    case SIOCSIFMTU: {
      const int mtu = static_cast<ifreq *>(data)->ifr_mtu;
      if (mtu < 1280 || static_cast<uint32_t>(mtu) > CBP_MTU) return EINVAL;
      return ifnet_set_mtu(ifp, static_cast<uint32_t>(mtu));
    }
    case SIOCSIFFLAGS: case SIOCSIFADDR: case SIOCSIFDSTADDR: return 0;
    case SIOCGIFMEDIA: return EOPNOTSUPP;
    default:
      printf("COACHZ pdp: ioctl 0x%lx unit %u unsupported\n", cmd, ifnet_unit(ifp));
      return EOPNOTSUPP;
  }
}
static errno_t bb_pdp_enqueue(ifnet_t ifp, mbuf_t m)
{
  auto *p = static_cast<bb_pdp_if *>(ifnet_softc(ifp));
  const size_t bytes = mbuf_pkthdr_len(m);
  uint8_t first = 0;
  if (!bytes || bytes > ifnet_mtu(ifp) || mbuf_copydata(m, 0, 1, &first)) {
    mbuf_freem(m);
    return EMSGSIZE;
  }
  IOLockLock(bb_pdp_lock);
  if (!(p->families & cbp_family_bit(first >> 4)) || p->blocked) {
    ++p->dropped;
    IOLockUnlock(bb_pdp_lock);
    mbuf_freem(m);
    return ENETDOWN;
  }
  // Keep admission ordered with bearer close and its queue purge.
  const errno_t status = ifnet_enqueue(ifp, m);
  IOLockUnlock(bb_pdp_lock);
  return status;
}
static void bb_pdp_start(ifnet_t)
{
  if (coachz_modem_data_kick) coachz_modem_data_kick();
}
static void bb_pdp_discard_pending(bb_pdp_if *p)
{
  for (uint32_t i = 0; i < p->count; ++i) mbuf_freem(p->pending[i]);
  p->dropped += p->count;
  p->count = 0;
}
static void bb_pdp_receive(uint32_t mux, const uint8_t *ip, uint32_t n, uint32_t version)
{
  if (!bb_pdp_lock || !cbp_mux_ok(mux) || !n || (version != 4 && version != 6)) return;
  auto *p = &bb_pdp_ifaces[mux - 1u];
  IOLockLock(bb_pdp_lock);
  const bool usable = p->ifp && (p->families & cbp_family_bit(version)) && !p->blocked;
  if (!usable) p->dropped++;
  IOLockUnlock(bb_pdp_lock);
  if (!usable || !(ifnet_flags(p->ifp) & IFF_UP)) return;
  mbuf_t m = nullptr;
  if (mbuf_allocpacket(MBUF_DONTWAIT, n, nullptr, &m) || !m) return;
  if (mbuf_copyback(m, 0, n, ip, MBUF_DONTWAIT)) { mbuf_freem(m); return; }
  mbuf_pkthdr_setrcvif(m, p->ifp);
  mbuf_pkthdr_setheader(m, mbuf_data(m));
  bpf_tap_in(p->ifp, DLT_RAW, m, nullptr, 0);
  ifnet_stat_increment_param inc = {};
  inc.packets_in = 1; inc.bytes_in = n;
  /* ifnet_input consumes the mbuf on both success and error. Do not double-free. */
  const errno_t status = ifnet_input(p->ifp, m, &inc);
  IOLockLock(bb_pdp_lock);
  if (status) ++p->dropped;
  else { ++p->rx; p->bytes_in += n; }
  IOLockUnlock(bb_pdp_lock);
}
static void bb_pdp_init()
{
  if (bb_pdp_initialized) return;
  bb_pdp_lock = IOLockAlloc();
  if (!bb_pdp_lock) return;
  const errno_t ipv4 = proto_register_plumber(PF_INET, IFNET_FAMILY_CELLULAR, bb_pdp_plumb, bb_pdp_unplumb);
  const errno_t ipv6 = proto_register_plumber(PF_INET6, IFNET_FAMILY_CELLULAR, bb_pdp_plumb, bb_pdp_unplumb);
  printf("COACHZ pdp: protocol plumbers IPv4 %d IPv6 %d\n", ipv4, ipv6);
  for (uint32_t i = 0; i < CBP_INTERFACES; i++) {
    auto *p = &bb_pdp_ifaces[i];
    char uniqueid[16];
    snprintf(uniqueid, sizeof(uniqueid), "pdp_ip%u", i);
    ifnet_init_eparams init = {};
    init.ver = IFNET_INIT_CURRENT_VERSION; init.len = sizeof init;
    init.uniqueid = uniqueid; init.uniqueid_len = static_cast<uint32_t>(strlen(uniqueid));
    init.flags = 0;
    init.sndq_maxlen = kBbPdpQueueLimit;
    init.name = "pdp_ip"; init.unit = i;
    init.family = IFNET_FAMILY_CELLULAR; init.type = IFT_CELLULAR; init.softc = p;
    init.pre_enqueue = bb_pdp_enqueue; init.start = bb_pdp_start; init.demux = bb_pdp_demux;
    init.add_proto = bb_pdp_add_proto; init.del_proto = bb_pdp_del_proto; init.ioctl = bb_pdp_ioctl;
    errno_t error = ifnet_allocate_extended(&init, &p->ifp);
    if (!error) {
      ifnet_set_hdrlen(p->ifp, 0); ifnet_set_addrlen(p->ifp, 0);
      ifnet_set_mtu(p->ifp, CBP_MTU);
      ifnet_set_flags(p->ifp, IFF_POINTOPOINT | IFF_MULTICAST, 0xffff);
      ifnet_set_eflags(p->ifp, IFEF_NOAUTOIPV6LL, IFEF_NOAUTOIPV6LL);
      error = ifnet_attach(p->ifp, nullptr);
      if (error) { ifnet_release(p->ifp); p->ifp = nullptr; }
    }
    if (!error) {
      error = bb_pdp_plumb(p->ifp, PF_INET);
      if (!error || error == EEXIST) error = bb_pdp_plumb(p->ifp, PF_INET6);
      if (!error || error == EEXIST) error = bpf_attach(p->ifp, DLT_RAW, 0, nullptr, nullptr);
    }
    printf("COACHZ pdp: pdp_ip%u mux %u registered result %d (initially down)\n", i, i + 1u, error);
  }
  coachz_modem_data_receiver(bb_pdp_receive);
  bb_pdp_initialized = 1;
}

static void bb_pdp_emit_dad_complete(unsigned mux, const uint8_t ipv6[16], uint8_t prefix_len)
{
  uint8_t sdu[32];
  const uint32_t sdu_len = xigua_wds_build_dad_complete_ind(ipv6, prefix_len, sdu, sizeof(sdu));
  if (!sdu_len) return;
  IOLockLock(bb_lock);
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; ++i) {
    const auto &cl = bb_qmux.client[i];
    const auto &pc = bb_pdp_clients[i];
    if (!cl.used || cl.service != CBD_SVC_WDS || cl.channel >= CBQ_CHANNELS) continue;
    if (!pc.active || pc.mux != mux || pc.family != 6u) continue;
    if (sdu_len + CBQ_HDR > sizeof(bb_out)) continue;
    const uint32_t hdr = cbq_frame_header(bb_out, sdu_len, CBD_SVC_WDS, cl.cid);
    memcpy(bb_out + hdr, sdu, sdu_len);
    bb_push(cl.channel ? CBH_QMUX2 : CBH_QMUX1, bb_out, hdr + sdu_len);
  }
  IOLockUnlock(bb_lock);
}

static uint8_t bb_pdp_mask_prefix(const uint8_t mask[16])
{
  uint8_t bits = 0;
  for (unsigned i = 0; i < 16u; ++i) {
    uint8_t b = mask[i];
    if (b == 0xffu) { bits += 8u; continue; }
    while (b & 0x80u) { ++bits; b <<= 1; }
    break;
  }
  return bits ? bits : 64u;
}

static void bb_pdp_check_dad(bb_pdp_if *p, unsigned mux)
{
  if (!p || !p->ifp || !(p->families & cbp_family_bit(6))) return;
  const uint64_t now = bb_now_ms64();
  if (p->dad_last_ms && now - p->dad_last_ms < 250u) return;
  p->dad_last_ms = now;
  ifaddr_t *addrs = nullptr;
  if (ifnet_get_address_list_family(p->ifp, &addrs, AF_INET6) || !addrs) return;
  uint8_t emit_addrs[4][16];
  uint8_t emit_prefixes[4];
  unsigned emit_count = 0;
  for (unsigned k = 0; addrs[k] && emit_count < 4u; ++k) {
    sockaddr_in6 sa = {};
    if (ifaddr_address(addrs[k], reinterpret_cast<sockaddr *>(&sa), sizeof(sa)) || sa.sin6_family != AF_INET6)
      continue;
    const uint8_t *ip6 = sa.sin6_addr.s6_addr;
    if (!xigua_ipv6_is_global(ip6)) continue;
    sockaddr_in6 nm = {};
    uint8_t prefix = 64u;
    if (!ifaddr_netmask(addrs[k], reinterpret_cast<sockaddr *>(&nm), sizeof(nm)) && nm.sin6_family == AF_INET6)
      prefix = bb_pdp_mask_prefix(nm.sin6_addr.s6_addr);
    if (prefix > 128u) prefix = 128u;
    bool seen = false;
    for (unsigned j = 0; j < p->dad_count; ++j) {
      if (p->dad_prefixes[j] == prefix && memcmp(p->dad_addrs[j], ip6, 16u) == 0) {
        seen = true;
        break;
      }
    }
    if (seen) continue;
    if (p->dad_count < 4u) {
      memcpy(p->dad_addrs[p->dad_count], ip6, 16u);
      p->dad_prefixes[p->dad_count] = prefix;
      ++p->dad_count;
    }
    memcpy(emit_addrs[emit_count], ip6, 16u);
    emit_prefixes[emit_count] = prefix;
    ++emit_count;
  }
  ifnet_free_address_list(addrs);
  for (unsigned e = 0; e < emit_count; ++e)
    bb_pdp_emit_dad_complete(mux, emit_addrs[e], emit_prefixes[e]);
}

static void bb_pdp_drain(bb_pdp_if *p, unsigned mux)
{
  if (p->count < kBbPdpTxBatch) {
    mbuf_t head = nullptr;
    if (!ifnet_dequeue_multi(p->ifp, kBbPdpTxBatch - p->count, &head, nullptr, nullptr, nullptr)) {
      while (head && p->count < kBbPdpTxBatch) {
        mbuf_t next = mbuf_nextpkt(head);
        mbuf_setnextpkt(head, nullptr);
        p->pending[p->count++] = head;
        head = next;
      }
      while (head) {
        mbuf_t next = mbuf_nextpkt(head);
        mbuf_freem(head);
        ++p->dropped;
        head = next;
      }
    }
  }
  uint32_t sent_any = 0, consumed = 0;
  for (uint32_t i = 0; i < p->count; ++i) {
    mbuf_t m = p->pending[i];
    const size_t length = mbuf_pkthdr_len(m);
    uint8_t *ip = bb_pdp_tx_data[i];
    if (!length || length > ifnet_mtu(p->ifp) || length > CBP_MTU ||
        mbuf_copydata(m, 0, length, ip) || !(p->families & cbp_family_bit(ip[0] >> 4))) {
      mbuf_freem(m);
      ++p->dropped;
      ifnet_stat_increment_out(p->ifp, 0, 0, 1);
      ++consumed;
      continue;
    }
    const int error = coachz_modem_data_send(mux, ip, static_cast<uint32_t>(length));
    if (error == EBUSY) {
      ++p->busy;
      break;
    }
    if (!error) {
      bpf_tap_out(p->ifp, DLT_RAW, m, nullptr, 0);
      ++p->tx;
      p->bytes_out += length;
      ifnet_stat_increment_out(p->ifp, 1, length, 0);
      sent_any = 1;
    } else {
      ++p->dropped;
      ifnet_stat_increment_out(p->ifp, 0, 0, 1);
    }
    mbuf_freem(m);
    ++consumed;
  }
  if (sent_any) ++p->batches;
  if (consumed) {
    for (uint32_t i = consumed; i < p->count; ++i) p->pending[i - consumed] = p->pending[i];
    p->count -= consumed;
  }
}

// Modem owner thread only; never hold bb_lock while calling the network stack or ringing GSI.
static void bb_pdp_poll()
{
  if (!bb_pdp_initialized) return;
  uint32_t active[CBP_INTERFACES];
  IOLockLock(bb_lock);
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) {
    if (!bb_qmux.client[i].used || bb_qmux.client[i].service != CBD_SVC_WDS ||
        bb_pdp_owners[i] != (1u + bb_qmux.client[i].cid + (uint32_t(bb_qmux.client[i].channel) << 8)))
      bzero(&bb_pdp_clients[i], sizeof bb_pdp_clients[i]);
  }
  const bool ready = cbd_format_ready(&bb_data) != 0;
  for (uint32_t i = 0; i < CBP_INTERFACES; i++) active[i] = ready ? cbp_active_families(bb_pdp_clients, CBQ_MAX_CLIENTS, i + 1u) : 0;
  IOLockUnlock(bb_lock);
  const unsigned first = bb_pdp_next++ % CBP_INTERFACES;
  for (unsigned offset = 0; offset < CBP_INTERFACES; ++offset) {
    const unsigned i = (first + offset) % CBP_INTERFACES;
    auto *p = &bb_pdp_ifaces[i];
    if (!p->ifp) continue;
    IOLockLock(bb_pdp_lock);
    const bool changed = p->families != active[i];
    if ((p->families & ~active[i]) || p->blocked) {
      bb_pdp_discard_pending(p);
      ifnet_purge(p->ifp);
    }
    if (!(active[i] & cbp_family_bit(6))) {
      p->dad_count = 0;
      p->dad_last_ms = 0;
    }
    p->families = active[i];
    const bool usable = p->families && !p->blocked;
    IOLockUnlock(bb_pdp_lock);
    if (changed) {
      ifnet_set_flags(p->ifp, active[i] ? IFF_RUNNING : 0, IFF_RUNNING);
      printf("COACHZ pdp: pdp_ip%u active families %u\n", i, active[i]);
    }
    if (usable && (ifnet_flags(p->ifp) & IFF_UP)) {
      if (active[i] & cbp_family_bit(6))
        bb_pdp_check_dad(p, i + 1u);
      bb_pdp_drain(p, i + 1u);
    }
  }
}
static IOReturn bb_pdp_block(uint32_t unit, uint32_t blocked)
{
  if (unit >= CBP_INTERFACES || !bb_pdp_lock) return kIOReturnBadArgument;
  IOLockLock(bb_pdp_lock); bb_pdp_ifaces[unit].blocked = !!blocked; IOLockUnlock(bb_pdp_lock);
  return kIOReturnSuccess;
}
static void bb_pdp_report(unsigned second)
{
  if (!bb_pdp_lock) return;
  IOLockLock(bb_pdp_lock);
  for (uint32_t i = 0; i < CBP_INTERFACES; i++) {
    const auto &p = bb_pdp_ifaces[i];
    uint32_t queued = 0;
    if (p.ifp) (void)ifnet_get_sndq_len(p.ifp, &queued);
    printf("COACHZ pdp: %u s unit %u families %u blocked %u queued %u tx %llu rx %llu drop %llu busy %llu staged %u batches %llu bytes_out %llu bytes_in %llu\n",
      second, i, p.families, p.blocked, queued, p.tx, p.rx, p.dropped, p.busy,
      p.count, p.batches, p.bytes_out, p.bytes_in);
  }
  IOLockUnlock(bb_pdp_lock);
}
}
