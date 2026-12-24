/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host tests: IOKit's sleeping lock over pthreads. A sleep may end without a wake-up, as in the kernel: its callers look again. */
#ifndef OPD_HOST_IOLOCKS_H
#define OPD_HOST_IOLOCKS_H
#include <pthread.h>
struct IOLock { pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER; pthread_cond_t wake = PTHREAD_COND_INITIALIZER; };
enum { THREAD_UNINT = 0 };
inline void IOLockLock(IOLock *l) { pthread_mutex_lock(&l->mutex); }
inline void IOLockUnlock(IOLock *l) { pthread_mutex_unlock(&l->mutex); }
inline int IOLockSleep(IOLock *l, void *, int) { return pthread_cond_wait(&l->wake, &l->mutex); }
inline void IOLockWakeup(IOLock *l, void *, bool) { pthread_cond_broadcast(&l->wake); }
#endif
