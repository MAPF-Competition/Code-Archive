#pragma once
// atlas::ImmutableMailbox<T> -- the single-slot immutable handoff from the slow planning
// domain to the fast execution domain. ONE mechanism, used for every planner->executor
// channel; PlanMailbox (runtime/plan_mailbox.h) is the PlanGeneration slot and
// ExecutionRuntime's command-input slot is the other. It was extracted from PlanMailbox
// unchanged -- same mutex, same shared_ptr<const T>, same latest-wins -- precisely so that
// the command plane does NOT get a second, differently-reasoned publish path.
//
// WHY a mailbox and not a shared vector. Defect D1 was a stale planner overwriting live
// shared state; defect D3 was two owners of execution state. The mailbox closes the
// handoff side of both: the planner NEVER writes execution state, it only drops an
// immutable, fully-constructed value into a single slot; the executor picks it up on its
// own thread and decides -- alone -- what to do with it. Because the handle is
// shared_ptr<const T>, a value is FROZEN at publication: nothing mutable is reachable
// through the handle, so a publication the executor has not yet read cannot mutate the
// state the executor is currently using.
//
// WHY THE HANDLE, AND NOT AN ATOMIC PER FIELD. A reader takes the WHOLE value in one
// acquire and holds a refcount on it for as long as it needs it. That is what makes the
// publication ATOMIC AT THE GRANULARITY OF THE VALUE: the reader observes a complete old
// value or a complete new one, never a mixture. Making the individual fields atomic
// instead would make each STORE indivisible while leaving the SET of them shearable --
// which is exactly how a fleet ends up executing one tick out of two generations. The
// refcount is also the double buffer: a publish never rewrites a buffer a reader may still
// hold, because the old buffer is not freed until the last reader drops it.
//
// Single slot, latest-wins. The planner publishes at the slow planning cadence and the
// executor reads at the fast tick cadence, so at most one unread value is meaningful; an
// older unread handle is simply superseded. Publication is a short non-hot-path critical
// section (recovery 4.1: "an atomic immutable handle or a short non-hot-path mutex"); the
// executor's read is one uncontended lock and one refcount increment per tick, which is
// nanoseconds against a tick measured in hundreds of microseconds.
//
// Framework-FREE: C++ standard library only.
#include <memory>
#include <mutex>

namespace atlas {

template <class T>
class ImmutableMailbox {
public:
    ImmutableMailbox() = default;
    explicit ImmutableMailbox(std::shared_ptr<const T> initial)
        : slot_(std::move(initial)) {}

    // The slot holds an immutable, shared handle; the mailbox itself owns the mutex and so
    // is neither copyable nor movable.
    ImmutableMailbox(const ImmutableMailbox&) = delete;
    ImmutableMailbox& operator=(const ImmutableMailbox&) = delete;
    ImmutableMailbox(ImmutableMailbox&&) = delete;
    ImmutableMailbox& operator=(ImmutableMailbox&&) = delete;

    // Drop a newly built, immutable value into the slot (planner thread). Latest-wins: an
    // unread older handle is superseded. A null handle is IGNORED, so a failed planning
    // cycle never clears a good pending value -- and, for the command inputs, never leaves
    // the executor with nothing to read.
    void publish(std::shared_ptr<const T> value) {
        if (!value) return;
        std::lock_guard<std::mutex> lock(mutex_);
        slot_ = std::move(value);
    }

    // Read the current handle (execution thread). Returns nullptr when nothing has been
    // published AND no initial value was installed. The returned shared handle keeps the
    // value alive for the whole of the reader's use of it, even if the planner republishes
    // concurrently -- so the reader must acquire ONCE and then use the handle it holds.
    std::shared_ptr<const T> latest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return slot_;
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return slot_ == nullptr;
    }

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const T> slot_;
};

}  // namespace atlas
