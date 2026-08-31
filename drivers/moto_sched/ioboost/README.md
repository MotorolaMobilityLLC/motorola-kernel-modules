# Verity kworker I/O boost

This code closes the completion-to-verification latency gap for fs-verity and
dm-verity kworkers. `UX_TYPE_IOBOOST` is transient and maps to the configured
MVP priority only while the verification worker is runnable.

## Kworker coverage

```mermaid
flowchart TD
    A[UX task] --> B[I/O dispatch]
    B --> C[Directly wakes a kworker]
    C --> D[UX_ENABLE_KWORKER]
    B --> E[I/O completion interrupt]
    E --> F[dm-verity or fs-verity verification work]
    F --> G[UX_ENABLE_VERITY_KWORKER]
```

`UX_ENABLE_KWORKER` covers the dispatch case: `current` normally remains the
UX task that issued the I/O. `UX_ENABLE_VERITY_KWORKER` covers the completion
case, where the original requester is not necessarily `current` and delayed
verification extends visible I/O latency.

## Verity attribution and lifetime

```mermaid
flowchart TD
    A[verity_end_io or fsverity_enqueue_verify_work] --> B[kretprobe entry]
    B --> C[Save dm-verity or fs-verity source in current task]
    C --> D[queue_work]
    D --> E[android_rvh_try_to_wake_up]
    E --> F[Set UX_TYPE_IOBOOST and trace boost=1]
    F --> G[Verification kworker runs]
    A --> H[kretprobe return]
    H --> I[Restore previous source context]
    G --> J[kworker leaves WALT runqueue]
    J --> K[Clear UX_TYPE_IOBOOST and trace boost=0]
```

The source remains valid from kretprobe entry until the probed function
returns. `UX_TYPE_IOBOOST` is cleared at kworker dequeue, not at kretprobe
return. The `verity_bh_work()` probe suppresses nested dm-verity attribution
when BH verification runs synchronously inside `verity_end_io()`.

## Kretprobe cost and compatibility

Each handler is deliberately minimal: it checks the feature bit, accesses the
current task context, and saves or restores one `u32` source value. It performs
no allocation, blocking operation, traversal, or logging. The handler work is
therefore negligible; the kretprobe framework dispatch is the primary cost.

Unlike a GKI hook, the target function is not an explicitly stable module
interface. If a kernel update renames or removes a target symbol, kretprobe
registration fails at initialization. ioboost is optional, rolls back any
registered probes, and leaves `moto_sched` running; this is not a module build
failure or a stability failure. The target symbol name must be updated for the
feature to be available again.

The `msched_boost_verity_kworker` ftrace event records `boost=1` when the label
is set and `boost=0` when it is cleared. The direct and verity completion paths
may later be consolidated into one kworker boost component.
