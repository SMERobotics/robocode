package org.technodot.ftc.twentysix.chronos

import kotlinx.coroutines.CancellableContinuation
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineExceptionHandler
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.TimeoutCancellationException
import kotlinx.coroutines.cancel
import kotlinx.coroutines.launch
import kotlinx.coroutines.suspendCancellableCoroutine
import java.util.concurrent.ConcurrentLinkedQueue
import kotlin.coroutines.ContinuationInterceptor
import kotlin.coroutines.CoroutineContext
import kotlin.coroutines.coroutineContext
import kotlin.coroutines.resume

/**
 * Joins an [orchestration] to the main loop of an OpMode.
 *
 * The main loop controls every subsystem on each cycle. The orchestration sets their targets and
 * waits until they are ready. Both run on the thread of the main loop: the orchestration advances
 * only inside [tick], from one wait to the next.
 *
 * ```
 * private val chronos = Chronos(::run)
 *
 * override fun loop() {
 *     chronos.tick()
 *     beginStage(Device::loop)
 *     chronos.throwIfFailed()
 *     if (!chronos.isActive) requestOpModeStop()
 *     telemetry.addData("step", chronos.status)
 *     pushTelemetry("running")
 * }
 *
 * override fun stop() {
 *     chronos.stop()
 *     beginStage(Device::stop)
 * }
 *
 * suspend fun run() {
 *     step("spin up") {
 *         start { DeviceExtake.setVelocity(1400.0) }
 *         until { DeviceExtake.isAtTarget() || wait(3.0) }
 *     }
 * }
 * ```
 *
 * `Device.loop()` runs after [tick], so new targets reach the hardware in the same cycle. It runs
 * before [throwIfFailed], so this includes the targets that `finally` blocks set after an exception.
 */
class Chronos(orchestration: suspend () -> Unit) {

    private val dispatcher = LoopDispatcher()
    private var failure: Throwable? = null
    private val scope = CoroutineScope(dispatcher + CoroutineExceptionHandler { _, e -> failure = e })
    private val job = scope.launch {
        try {
            orchestration()
        } catch (e: TimeoutCancellationException) {
            failure = e // The handler ignores it because it is a CancellationException.
        }
    }

    /** `true` until the orchestration completes, fails, or stops. */
    val isActive: Boolean get() = job.isActive

    /** The named steps that run now and their durations, for example `aim 0.42 s`. */
    val status: String get() = dispatcher.runningSteps.joinToString()

    /** Runs the orchestration until each of its coroutines waits for the next tick. */
    fun tick() = dispatcher.tick()

    /** Throws the exception that the orchestration did not catch, if there is one. */
    fun throwIfFailed() {
        failure?.let { throw it }
    }

    /** Cancels the orchestration and runs its `finally` blocks. */
    fun stop() {
        scope.cancel()
        dispatcher.tick()
    }
}

/**
 * Runs coroutines on the thread that calls [tick].
 *
 * The queues are concurrent because `delay` and `withTimeout` resume and cancel coroutines from a
 * timer thread.
 */
class LoopDispatcher : CoroutineDispatcher() {

    private val immediateQueue = ConcurrentLinkedQueue<Runnable>()
    private val nextTickQueue = ConcurrentLinkedQueue<CancellableContinuation<Unit>>()
    internal val runningSteps = mutableListOf<RunningStep>()

    override fun dispatch(context: CoroutineContext, block: Runnable) {
        immediateQueue.add(block)
    }

    /** Suspends the current coroutine until the next [tick]. */
    suspend fun nextTick(): Unit = suspendCancellableCoroutine { continuation ->
        nextTickQueue.add(continuation)
        continuation.invokeOnCancellation { nextTickQueue.remove(continuation) }
    }

    /** Resumes the coroutines that wait for this tick, then runs tasks until no task is ready. */
    fun tick() {
        repeat(nextTickQueue.size) {
            nextTickQueue.poll()?.takeIf { it.isActive }?.resume(Unit)
        }
        repeat(MAX_TASKS_PER_TICK) {
            val task = immediateQueue.poll() ?: return
            task.run()
        }
        check(immediateQueue.isEmpty()) {
            "More than $MAX_TASKS_PER_TICK tasks in one tick. Does a coroutine loop without waiting for the next tick?"
        }
    }

    private companion object {
        const val MAX_TASKS_PER_TICK = 10_000
    }
}

/** Limits each block of the DSL to the methods of its own receiver. */
@DslMarker
annotation class OrchestrationDsl

/** The receiver of `start` blocks. */
@OrchestrationDsl
class OrchestrationScope(private val dispatcher: LoopDispatcher) {

    /**
     * Waits until [condition] is `true`. Checks it once per tick, from the next tick on.
     *
     * The first check waits because a subsystem reports on a new target only after its next update.
     */
    suspend fun until(condition: UntilScope.() -> Boolean) {
        val scope = UntilScope()
        do dispatcher.nextTick() while (!scope.condition())
    }

    /**
     * Runs `start` once, then `tick` and `until` once per tick, and ends when `until` returns `true`.
     * A step with a [name] appears in [Chronos.status] while it runs.
     *
     * `finally` runs last, also after an exception or a cancellation. It cannot wait, so a cancellation
     * cannot interrupt it. To wait between `until` and `finally`, put the `until` in a nested step:
     *
     * ```
     * step("shoot") {
     *     start {
     *         DeviceTransfer.open()
     *         step { until { shots >= 4 || wait(5.0) } }
     *         until { wait(1.0) }
     *     }
     *     finally { DeviceTransfer.close() }
     * }
     * ```
     */
    suspend fun step(name: String? = null, configure: StepBuilder.() -> Unit) {
        val step = StepBuilder().apply(configure)
        step.requireExitCondition()
        if (name == null) execute(step) else {
            val runningStep = RunningStep(name)
            dispatcher.runningSteps += runningStep
            try {
                execute(step)
            } finally {
                dispatcher.runningSteps -= runningStep
            }
        }
    }

    private suspend fun execute(step: StepBuilder) {
        try {
            step.startBlock?.invoke(this)
            step.untilBlock?.let { isComplete ->
                until {
                    step.tickBlock?.invoke(ImmediateScope)
                    isComplete()
                }
            }
        } finally {
            step.finallyBlock?.invoke(ImmediateScope)
        }
    }
}

/** A named step that started when this object was made. */
internal class RunningStep(private val name: String) {

    private val startTimeNanos = System.nanoTime()

    override fun toString() = "%s %.2f s".format(name, (System.nanoTime() - startTimeNanos) / 1_000_000_000.0)
}

/** The receiver of `step` blocks. */
@OrchestrationDsl
class StepBuilder {

    internal var startBlock: (suspend OrchestrationScope.() -> Unit)? = null
        private set
    internal var tickBlock: (ImmediateScope.() -> Unit)? = null
        private set
    internal var untilBlock: (UntilScope.() -> Boolean)? = null
        private set
    internal var finallyBlock: (ImmediateScope.() -> Unit)? = null
        private set

    /** Runs [block] once, before the first tick of the step. */
    fun start(block: suspend OrchestrationScope.() -> Unit) {
        check(startBlock == null) { "A step can have only one start block" }
        startBlock = block
    }

    /** Runs [block] on each tick, before `until`. */
    fun tick(block: ImmediateScope.() -> Unit) {
        check(tickBlock == null) { "A step can have only one tick block" }
        tickBlock = block
    }

    /** Ends the step when [condition] is `true`. */
    fun until(condition: UntilScope.() -> Boolean) {
        check(untilBlock == null) { "A step can have only one until block" }
        untilBlock = condition
    }

    /** Runs [block] when the step ends for any reason. */
    fun finally(block: ImmediateScope.() -> Unit) {
        check(finallyBlock == null) { "A step can have only one finally block" }
        finallyBlock = block
    }

    internal fun requireExitCondition() {
        check(tickBlock == null || untilBlock != null) { "A step with a tick block must have an until block" }
    }
}

/** The receiver of `tick` and `finally` blocks. It is empty because these blocks cannot wait. */
@OrchestrationDsl
object ImmediateScope

/** The receiver of `until` blocks. */
@OrchestrationDsl
class UntilScope {

    private val startTimeNanos = System.nanoTime()

    /** Returns `true` when [seconds] have elapsed since the start of this `until`. */
    fun wait(seconds: Double): Boolean {
        val elapsedSeconds = (System.nanoTime() - startTimeNanos) / 1_000_000_000.0
        return elapsedSeconds >= seconds
    }
}

/** Calls [OrchestrationScope.until] with the [LoopDispatcher] of the current coroutine. */
suspend fun until(condition: UntilScope.() -> Boolean) = currentOrchestrationScope().until(condition)

/** Calls [OrchestrationScope.step] with the [LoopDispatcher] of the current coroutine. */
suspend fun step(name: String? = null, configure: StepBuilder.() -> Unit) =
    currentOrchestrationScope().step(name, configure)

private suspend fun currentOrchestrationScope(): OrchestrationScope {
    val dispatcher = coroutineContext[ContinuationInterceptor] as? LoopDispatcher
    return OrchestrationScope(checkNotNull(dispatcher) { "The current coroutine does not run on a LoopDispatcher" })
}
