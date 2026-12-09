/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_TOKENS_H
#define IRIS_SC8180X_TOKENS_H
/* Legacy HFI carries 32-bit opaque tags. Input tag zero belongs to EOS.
 * OUTPUT2 encodes a slot in five low bits; upper bits are a generation.
 * Reserve one output generation for terminal cleanup, even if firmware
 * repeatedly returns the same output slot. Never alias a retired tag.
 */
#define SC_TAG_SLOT_BITS 5u
#define SC_TAG_SLOT_MASK 31u
#define SC_TAG_GENERATION_MAX (~0u >> SC_TAG_SLOT_BITS)
#define SC_SESSION_FRAME_MAX (SC_TAG_GENERATION_MAX - 1u)
#define SC_INPUT_COOKIE_MAX (~0u)
_Static_assert(sizeof(unsigned int)==4,"legacy HFI tag width");
#endif
