#ifndef GPIB_MESSAGE_INTERNAL_H
#define GPIB_MESSAGE_INTERNAL_H

#include "gpib/gpib_4882.h"

enum { MSG_READY, MSG_PROGRESS, MSG_DONE, MSG_DISCARD, MSG_OVERFLOW, MSG_CLEAR };
enum { MSG_PUSH, MSG_POP, MSG_FULL };
#if GPIB_CFG_DIAG_LEVEL >= 2
const char *gpib_msg_header(unsigned index);
#endif

#if GPIB_CFG_DIAG_LEVEL > 0
#define MSG(call) do { call; } while (0)
void gpib_msg_status(gpib_4882_t *m, bool force);
void gpib_msg_input(gpib_4882_t *m, bool suppressed);
void gpib_msg_emit(gpib_4882_t *m, uint16_t kind, uint16_t a, uint16_t b, uint32_t c);
void gpib_msg_output(gpib_4882_t *m, unsigned action);
static inline void msg_inc(uint32_t *value) {
    if (*value != UINT32_MAX) ++*value;
}
#define MSG_COUNT(m, key) msg_inc(&(m)->diag.counts.key)
#define MSG_EVENT(m, name, a, b, c) gpib_msg_emit(m, GPIB_TRC_##name, (uint16_t)(a), (uint16_t)(b), (uint32_t)(c))
#else
#define MSG(call) ((void)0)
#define MSG_COUNT(m, key) ((void)0)
#define MSG_EVENT(m, name, a, b, c) ((void)0)
#endif

#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
#define ERRORS(call) do { call; } while (0)
void gpib_msg_error(gpib_4882_t *m, int16_t code, uint16_t offset);
#else
#define ERRORS(call) ((void)0)
#endif
#define MSG_ERROR(m, code) ERRORS(gpib_msg_error(m, code, (m)->diag.offset))
#define MSG_ASYNC(m, code) ERRORS(gpib_msg_error(m, code, UINT16_MAX))

#endif
