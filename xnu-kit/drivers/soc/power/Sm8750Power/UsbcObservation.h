/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026 Leo Zhang. */
#pragma once
#include "ChargeContract.h"
#include "Sm8750UsbcContract.h"

#ifdef __cplusplus
extern "C" {
#endif
void sm8750_usbc_observation_other(Sm8750UsbcObservation *out);
uint32_t sm8750_usbc_other_presence(void);
#ifdef __cplusplus
}
#endif

static inline int sm8750_usbc_observation_fresh_any(const Sm8750UsbcObservation *s, uint64_t now_ms)
{
    return s && s->version == SM8750_USBC_OBSERVATION_VERSION && s->owned && s->ready && s->valid &&
           s->connector >= 1 && s->connector <= 2 && s->status_bytes >= 9 && s->status_bytes <= 16 &&
           now_ms >= s->updated_ms && now_ms <= s->expires_ms;
}

/* Called only by the command owner's worker. An ACK's
 * MessageIn is never exposed as connector status. No commands are generated. */
static inline Sm8750UsbcObservation sm8750_usbc_observe(const Sm8750ChargeContract *c,
                                                     int owned, int ready, uint64_t now_ms)
{
    Sm8750UsbcObservation s = {};
    s.version = SM8750_USBC_OBSERVATION_VERSION;
    s.owned = owned != 0;
    s.ready = owned && ready && c->linked && c->initialized && !c->quarantined;
    s.valid = s.ready && sm8750_contract_status_fresh(c, now_ms);
    s.generation = c->generation; s.seq = c->seq;
    s.updated_ms = c->updated_ms; s.expires_ms = c->updated_ms + SM8750_CONTRACT_FRESH_MS;
    s.ucsi_version = c->version; s.connector = c->connector;
    if (s.valid) {
        s.status_bytes = c->status_bytes;
        for (unsigned i = 0; i != 16; ++i) s.status[i] = c->status_raw[i];
    }
    return s;
}

/* Observe the sibling connector on multi-connector PPMs (c->cap_connectors > 1). */
static inline Sm8750UsbcObservation sm8750_usbc_observe_other(const Sm8750ChargeContract *c,
                                                           int owned, int ready, uint64_t now_ms)
{
    Sm8750UsbcObservation s = {};
    s.version = SM8750_USBC_OBSERVATION_VERSION;
    s.owned = owned != 0;
    s.ready = owned && ready && c->linked && c->initialized && !c->quarantined &&
              c->cap_connectors > 1 && c->other_connector != 0;
    s.valid = s.ready && c->other_valid && !c->notify_pending &&
              now_ms >= c->other_updated_ms && (now_ms - c->other_updated_ms) <= SM8750_CONTRACT_FRESH_MS;
    s.generation = c->generation; s.seq = c->other_seq;
    s.updated_ms = c->other_updated_ms; s.expires_ms = c->other_updated_ms + SM8750_CONTRACT_FRESH_MS;
    s.ucsi_version = c->version; s.connector = c->other_connector;
    if (s.valid) {
        s.status_bytes = c->other_status_bytes;
        for (unsigned i = 0; i != 16; ++i) s.status[i] = c->other_status_raw[i];
    }
    return s;
}
