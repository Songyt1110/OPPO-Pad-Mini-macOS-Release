/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host tests: a kernel thread as a detached pthread. */
#ifndef OPD_HOST_KERN_THREAD_H
#define OPD_HOST_KERN_THREAD_H
#include <pthread.h>
typedef pthread_t thread_t;
typedef int wait_result_t;
enum { KERN_SUCCESS = 0, KERN_FAILURE = 5 };
struct OpdHostThread { void (*run)(void *, wait_result_t); void *argument; };
inline void *opdHostThread(void *p) {
    const OpdHostThread t = *static_cast<OpdHostThread *>(p);
    delete static_cast<OpdHostThread *>(p);
    t.run(t.argument, 0);
    return nullptr;
}
inline int kernel_thread_start(void (*run)(void *, wait_result_t), void *argument, thread_t *thread) {
    OpdHostThread *t = new OpdHostThread{run, argument};
    if (!pthread_create(thread, nullptr, opdHostThread, t)) return KERN_SUCCESS;
    delete t;
    return KERN_FAILURE;
}
inline void thread_deallocate(thread_t thread) { pthread_detach(thread); }
#endif
