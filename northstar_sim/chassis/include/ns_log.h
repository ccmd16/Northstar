#ifndef NS_LOG_H
#define NS_LOG_H
#include "ns_runtime.h"
#include <stdatomic.h>
#ifdef __cplusplus
extern "C" {
#endif

/* SPSC queue. Producer never blocks or writes to a filesystem. Use one consumer.
 * The sink owns storage, nonblocking policy, run metadata and synchronization. */
enum { NS_LOG_DEPTH=32, NS_RECORD_BYTES=192 };
typedef struct { uint8_t data[NS_RECORD_BYTES]; } NsRecord;
typedef struct {
    NsRecord slot[NS_LOG_DEPTH];
    atomic_uint head, tail;
    uint32_t seq, dropped;
} NsJournal;
void ns_journal_init(NsJournal *q);
int ns_log_push(NsJournal *q,uint32_t now_us,const NsInput *sample,const NsCycle *cy);
int ns_log_pop(NsJournal *q,NsRecord *record);
#ifdef __cplusplus
}
#endif
#endif
