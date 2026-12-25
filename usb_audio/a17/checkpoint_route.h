/* Include after the capture service. Call from a main-loop task boundary,
   after the stock task returns and outside IRQs or USB critical sections. */
enum { CAPTURE_CHECKPOINT_SKIPPED=-2, CAPTURE_CHECKPOINT_BUSY=-3 };

static inline int capture_at_task_boundary(Worker *worker,volatile uint8_t *semaphore,
                                           int in_thread_mode){
 if(!in_thread_mode||worker->phase!=STREAM||worker->probe!=DSP_PROBE_DONE||semaphore[1]!=1)return CAPTURE_CHECKPOINT_SKIPPED;
 uint8_t free=1;
 if(!__atomic_compare_exchange_n(semaphore,&free,0,0,__ATOMIC_ACQUIRE,__ATOMIC_RELAXED))
   return CAPTURE_CHECKPOINT_BUSY;

 int result=service_capture_block(worker);
 if(result<0){
   worker->late++;
   if(worker->timing.mode==TIMING_SPI&&worker->timing.fault)worker->phase=STOPPED;
   else stop_producer(worker);
 }
 __atomic_store_n(semaphore,1,__ATOMIC_RELEASE);
 return result;
}
