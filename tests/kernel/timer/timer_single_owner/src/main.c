/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#if CONFIG_MP_MAX_NUM_CPUS < 2
#error "Single-owner timer test requires at least two CPUs"
#endif

/**
 * @brief Single-owner SMP system timer tests
 * @defgroup kernel_timer_single_owner_tests Single-owner SMP system timer
 * @ingroup all_tests
 * @{
 * @}
 */

#define STACK_SIZE (1024 + CONFIG_TEST_EXTRA_STACK_SIZE)
#if CONFIG_MP_MAX_NUM_CPUS > 8
#define MAX_WORKERS 8
#else
#define MAX_WORKERS CONFIG_MP_MAX_NUM_CPUS
#endif

/* Duration the secondary CPU keeps local interrupts masked. Long enough for
 * multiple 10 ms periodic timer expirations to fire on the boot CPU.
 */
#define SECONDARY_LOCK_US      100000U
#define PERIODIC_PERIOD_MS     10
#define MIN_EXPIRIES_LOCKED    3
#define MAX_EXPIRY_GAP_MS      50U
#define MIN_TIMESLICE_SWITCHES 4

/* A deadline that gets lost is only served along with the next one. The tests
 * below keep that one at least 200 ms away, so that MAX_LATE_MS can leave room
 * for an emulator on a busy host.
 */
#define MAX_LATE_MS       100U
#define LOST_DEADLINE_US  1000000U
#define MASKED_ITERS      20
#define MASKED_REQUEST_MS 10U
#define BOOT_LOCK_US      60000U
#define COMPETING_TEST_MS 2000
#define COMPETING_BOOT_MS 400U
#define COMPETING_MAX_MS  30U
#define HANDLER_MS        200U

/* Iterations per CPU for concurrent timer start/stop/sleep stress testing. */
#define STRESS_ITERS 80

static K_THREAD_STACK_ARRAY_DEFINE(worker_stacks, MAX_WORKERS, STACK_SIZE);
static struct k_thread worker_threads[MAX_WORKERS];
static struct k_timer worker_timers[MAX_WORKERS];

static atomic_t isr_on_boot_cpu;
static atomic_t isr_on_non_boot_cpu;
static atomic_t stress_done;

static struct k_spinlock blackout_lock;
static bool secondary_irq_locked;
static uint32_t expiries_while_locked;
static uint32_t lock_start_cyc;
static uint32_t prev_locked_expiry_cyc;
static uint32_t max_locked_gap_cyc;

static struct k_sem secondary_ready_sem;
static struct k_sem stress_start_sem;

static int current_cpu_id(void)
{
	unsigned int key = arch_irq_lock();
	int id = arch_curr_cpu()->id;

	arch_irq_unlock(key);
	return id;
}

static void owner_check_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	if (arch_curr_cpu()->id == 0) {
		(void)atomic_inc(&isr_on_boot_cpu);
		K_SPINLOCK(&blackout_lock) {
			if (secondary_irq_locked) {
				uint32_t now = k_cycle_get_32();
				uint32_t prev = (expiries_while_locked == 0U)
							? lock_start_cyc
							: prev_locked_expiry_cyc;
				int32_t delta = (int32_t)(now - prev);

				if ((delta > 0) && ((uint32_t)delta > max_locked_gap_cyc)) {
					max_locked_gap_cyc = (uint32_t)delta;
				}
				prev_locked_expiry_cyc = now;
				expiries_while_locked++;
			}
		}
	} else {
		(void)atomic_inc(&isr_on_non_boot_cpu);
	}
}

static struct k_timer owner_timer;

static void timer_single_owner_before(void *fixture)
{
	ARG_UNUSED(fixture);

	k_timer_init(&owner_timer, owner_check_expiry, NULL);
}

static void timer_single_owner_after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)k_timer_cleanup(&owner_timer);
}

static void secondary_blackout_worker(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	/* Arm timeouts from the secondary CPU first. Without
	 * CONFIG_TIMER_SINGLE_OWNER, these calls program this CPU's local
	 * comparator and migrate timer ownership away from CPU 0.
	 */
	for (int i = 0; i < 5; i++) {
		k_sleep(K_MSEC(5));
	}

	zassert_equal(current_cpu_id(), 1, "worker not running on CPU 1");

	/* Signal CPU 0 that we are about to mask local interrupts, then hold
	 * local interrupts off for SECONDARY_LOCK_US using arch_irq_lock()
	 * (not irq_lock(), which would acquire the global SMP lock).
	 */
	k_sem_give(&secondary_ready_sem);

	unsigned int key = arch_irq_lock();

	K_SPINLOCK(&blackout_lock) {
		lock_start_cyc = k_cycle_get_32();
		secondary_irq_locked = true;
	}
	k_busy_wait(SECONDARY_LOCK_US);
	K_SPINLOCK(&blackout_lock) {
		uint32_t end_cyc = k_cycle_get_32();

		if (expiries_while_locked > 0U) {
			int32_t tail_delta = (int32_t)(end_cyc - prev_locked_expiry_cyc);

			if ((tail_delta > 0) && ((uint32_t)tail_delta > max_locked_gap_cyc)) {
				max_locked_gap_cyc = (uint32_t)tail_delta;
			}
		}
		secondary_irq_locked = false;
	}

	arch_irq_unlock(key);
}

/**
 * @brief Verify secondary CPU local IRQ masking causes no timeout blackout.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * Pin a worker to CPU 1, have it arm timeouts (which would migrate timer
 * ownership without CONFIG_TIMER_SINGLE_OWNER), and then mask local interrupts
 * on CPU 1 with arch_irq_lock() for 100 ms. Meanwhile a periodic 10 ms k_timer
 * runs and records which CPU services its ISR, how many expirations fire while
 * CPU 1 has interrupts masked, and the maximum cycle gap across the masked
 * window so a late catch-up burst cannot mask a mid-window blackout.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_no_blackout_on_secondary_irq_lock)
{
	if (arch_num_cpus() < 2U) {
		ztest_test_skip();
	}

	int prio = k_thread_priority_get(k_current_get());
	uint32_t locked_expiries = 0U;
	uint32_t max_gap_cyc = 0U;
	k_tid_t tid;
	int ret;

	atomic_set(&isr_on_boot_cpu, 0);
	atomic_set(&isr_on_non_boot_cpu, 0);
	K_SPINLOCK(&blackout_lock) {
		secondary_irq_locked = false;
		expiries_while_locked = 0U;
		lock_start_cyc = 0U;
		prev_locked_expiry_cyc = 0U;
		max_locked_gap_cyc = 0U;
	}
	k_sem_init(&secondary_ready_sem, 0, 1);

	tid = k_thread_create(&worker_threads[0], worker_stacks[0], STACK_SIZE,
			      secondary_blackout_worker, NULL, NULL, NULL, prio, 0, K_FOREVER);

	ret = k_thread_cpu_pin(tid, 1);
	zassert_equal(ret, 0, "k_thread_cpu_pin(1) failed: %d", ret);

	k_timer_start(&owner_timer, K_MSEC(PERIODIC_PERIOD_MS), K_MSEC(PERIODIC_PERIOD_MS));

	k_thread_start(tid);

	ret = k_sem_take(&secondary_ready_sem, K_MSEC(2000));
	zassert_equal(ret, 0, "secondary worker did not become ready");

	ret = k_thread_join(tid, K_MSEC(2000));
	zassert_equal(ret, 0, "secondary worker did not finish");

	k_timer_stop(&owner_timer);

	K_SPINLOCK(&blackout_lock) {
		locked_expiries = expiries_while_locked;
		max_gap_cyc = max_locked_gap_cyc;
	}

	uint64_t max_gap_ms = k_cyc_to_ms_ceil64((uint64_t)max_gap_cyc);

	TC_PRINT("max timer gap while CPU 1 masked IRQs: %llu ms\n",
		 (unsigned long long)max_gap_ms);

	zassert_equal(atomic_get(&isr_on_non_boot_cpu), 0,
		      "timer ISR ran %ld times on non-boot CPU",
		      (long)atomic_get(&isr_on_non_boot_cpu));
	zassert_true(atomic_get(&isr_on_boot_cpu) > 0, "timer ISR never ran on boot CPU");
	zassert_true(locked_expiries >= MIN_EXPIRIES_LOCKED,
		     "expected >= %d timer expirations while CPU 1 masked IRQs, got %u",
		     MIN_EXPIRIES_LOCKED, locked_expiries);
	zassert_true(max_gap_ms <= MAX_EXPIRY_GAP_MS,
		     "max timer gap while CPU 1 masked IRQs was %llu ms (limit %u ms)",
		     (unsigned long long)max_gap_ms, MAX_EXPIRY_GAP_MS);
}

static void secondary_wakeup_worker(void *p1, void *p2, void *p3)
{
	int expected_cpu = POINTER_TO_INT(p1);
	struct k_timer *local_timer = &worker_timers[0];

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_timer_init(local_timer, owner_check_expiry, NULL);

	zassert_equal(current_cpu_id(), expected_cpu, "worker ran on CPU %d, expected %d",
		      current_cpu_id(), expected_cpu);

	for (int i = 0; i < 5; i++) {
		int64_t before = k_uptime_get();

		k_timer_start(local_timer, K_MSEC(5), K_NO_WAIT);
		(void)k_timer_status_sync(local_timer);
		k_sleep(K_MSEC(5));

		zassert_true(k_uptime_get() >= before, "uptime went backwards on CPU %d",
			     expected_cpu);
		zassert_equal(current_cpu_id(), expected_cpu, "worker migrated off CPU %d",
			      expected_cpu);
	}

	(void)k_timer_cleanup(local_timer);
}

/**
 * @brief Verify timeouts armed on every secondary CPU expire on CPU 0 and wake callers.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * Pin a worker to each secondary CPU, arm one-shot k_timer and k_sleep
 * timeouts from that CPU, and verify that the worker wakes up via IPI while
 * every timer ISR executes exclusively on CPU 0.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_secondary_cpu_timeouts_fire_on_boot_cpu)
{
	unsigned int ncpus = arch_num_cpus();

	if (ncpus < 2U) {
		ztest_test_skip();
	}

	int prio = k_thread_priority_get(k_current_get());

	atomic_set(&isr_on_boot_cpu, 0);
	atomic_set(&isr_on_non_boot_cpu, 0);

	for (unsigned int cpu = 1U; cpu < ncpus; cpu++) {
		k_tid_t tid;
		int ret;

		tid = k_thread_create(&worker_threads[0], worker_stacks[0], STACK_SIZE,
				      secondary_wakeup_worker, INT_TO_POINTER((int)cpu), NULL, NULL,
				      prio, 0, K_FOREVER);

		ret = k_thread_cpu_pin(tid, (int)cpu);
		zassert_equal(ret, 0, "k_thread_cpu_pin(%u) failed: %d", cpu, ret);

		k_thread_start(tid);

		ret = k_thread_join(tid, K_MSEC(3000));
		zassert_equal(ret, 0, "worker on CPU %u timed out", cpu);
	}

	zassert_equal(atomic_get(&isr_on_non_boot_cpu), 0,
		      "timer ISR ran %ld times on non-boot CPU",
		      (long)atomic_get(&isr_on_non_boot_cpu));
	zassert_true(atomic_get(&isr_on_boot_cpu) > 0, "expected timer ISRs on boot CPU");
}

static void stress_reprogram_worker(void *p1, void *p2, void *p3)
{
	int cpu = POINTER_TO_INT(p1);
	struct k_timer *local_timer = &worker_timers[cpu];

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_timer_init(local_timer, owner_check_expiry, NULL);
	(void)k_sem_take(&stress_start_sem, K_FOREVER);

	for (int i = 0; i < STRESS_ITERS; i++) {
		k_timer_start(local_timer, K_TICKS(1 + ((i + cpu) % 3)), K_NO_WAIT);
		if ((i & 1) == 0) {
			k_timer_stop(local_timer);
		} else {
			k_sleep(K_TICKS(1));
		}
	}

	(void)k_timer_cleanup(local_timer);
	(void)atomic_inc(&stress_done);
}

/**
 * @brief Stress concurrent timer reprogramming across all CPUs.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * Run pinned workers across every CPU concurrently starting, stopping, and
 * expiring short timeouts to exercise serialized cross-CPU comparator writes
 * and locked ISR disarming (especially multi-word writes on 32-bit targets).
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_concurrent_reprogram_across_cpus)
{
	unsigned int ncpus = MIN(arch_num_cpus(), (unsigned int)MAX_WORKERS);

	if (ncpus < 2U) {
		ztest_test_skip();
	}

	int prio = k_thread_priority_get(k_current_get());
	k_tid_t tids[MAX_WORKERS];

	atomic_set(&isr_on_boot_cpu, 0);
	atomic_set(&isr_on_non_boot_cpu, 0);
	atomic_set(&stress_done, 0);
	k_sem_init(&stress_start_sem, 0, ncpus);

	for (unsigned int cpu = 0U; cpu < ncpus; cpu++) {
		int ret;

		tids[cpu] = k_thread_create(&worker_threads[cpu], worker_stacks[cpu], STACK_SIZE,
					    stress_reprogram_worker, INT_TO_POINTER((int)cpu), NULL,
					    NULL, prio, 0, K_FOREVER);

		ret = k_thread_cpu_pin(tids[cpu], (int)cpu);
		zassert_equal(ret, 0, "k_thread_cpu_pin(%u) failed: %d", cpu, ret);

		k_thread_start(tids[cpu]);
	}

	for (unsigned int cpu = 0U; cpu < ncpus; cpu++) {
		k_sem_give(&stress_start_sem);
	}

	for (unsigned int cpu = 0U; cpu < ncpus; cpu++) {
		int ret = k_thread_join(tids[cpu], K_MSEC(5000));

		zassert_equal(ret, 0, "stress worker on CPU %u timed out", cpu);
	}

	zassert_equal(atomic_get(&stress_done), (atomic_val_t)ncpus,
		      "not all stress workers completed");
	zassert_equal(atomic_get(&isr_on_non_boot_cpu), 0,
		      "timer ISR ran %ld times on non-boot CPU",
		      (long)atomic_get(&isr_on_non_boot_cpu));
}

/* One-shot timer, and the cycle counts that tell how late it expired. */
struct deadline {
	struct k_timer timer;
	uint32_t ms;
	uint32_t start_cyc;
	uint32_t expiry_cyc;
	atomic_t expired;
};

static struct deadline deadlines[MAX(MAX_WORKERS, 4)];
static atomic_t boot_cpu_ready;
static atomic_t requests_done;
static uint32_t boot_ready_cyc;
static atomic_t max_late_us;
static atomic_t early_expiries;
static atomic_t lost_deadlines;

static void deadline_expired(struct k_timer *timer)
{
	struct deadline *d = CONTAINER_OF(timer, struct deadline, timer);

	d->expiry_cyc = k_cycle_get_32();
	owner_check_expiry(timer);
	(void)atomic_set(&d->expired, 1);
}

static void deadline_start(struct deadline *d, uint32_t ms)
{
	(void)atomic_set(&d->expired, 0);
	d->ms = ms;
	d->start_cyc = k_cycle_get_32();
	k_timer_start(&d->timer, K_MSEC(ms), K_NO_WAIT);
}

static bool deadline_wait(struct deadline *d)
{
	return WAIT_FOR(atomic_get(&d->expired) != 0, LOST_DEADLINE_US, arch_nop());
}

/* Record how an expired timer did. It is due up to two ticks after the time
 * asked for: one from converting that to ticks, one from starting within a
 * tick. It is not late before @p ready_cyc either, if given.
 */
static void deadline_check(const struct deadline *d, const uint32_t *ready_cyc)
{
	uint32_t due_cyc = d->start_cyc + k_ms_to_cyc_ceil32(d->ms);

	/* A ticking kernel counts from the last tick it got to process, so there
	 * a tick interrupt that is late makes timers expire early.
	 */
	if (IS_ENABLED(CONFIG_TICKLESS_KERNEL) && ((int32_t)(d->expiry_cyc - due_cyc) < 0)) {
		(void)atomic_inc(&early_expiries);
		return;
	}

	due_cyc += k_ticks_to_cyc_ceil32(2);
	if ((ready_cyc != NULL) && ((int32_t)(*ready_cyc - due_cyc) > 0)) {
		due_cyc = *ready_cyc;
	}

	int32_t late_cyc = (int32_t)(d->expiry_cyc - due_cyc);
	atomic_val_t late_us = (late_cyc > 0) ? k_cyc_to_us_ceil32((uint32_t)late_cyc) : 0;
	atomic_val_t prev = atomic_get(&max_late_us);

	while ((late_us > prev) && !atomic_cas(&max_late_us, prev, late_us)) {
		prev = atomic_get(&max_late_us);
	}
}

static void deadlines_reset(void)
{
	atomic_set(&isr_on_non_boot_cpu, 0);
	atomic_set(&boot_cpu_ready, 0);
	atomic_set(&requests_done, 0);
	atomic_set(&max_late_us, 0);
	atomic_set(&early_expiries, 0);
	atomic_set(&lost_deadlines, 0);
	for (size_t i = 0; i < ARRAY_SIZE(deadlines); i++) {
		k_timer_init(&deadlines[i].timer, deadline_expired, NULL);
	}
}

static void deadlines_verify(const char *what)
{
	TC_PRINT("%s: max lateness %ld us\n", what, (long)atomic_get(&max_late_us));
	zassert_equal(atomic_get(&lost_deadlines), 0, "%s: %ld deadlines lost", what,
		      (long)atomic_get(&lost_deadlines));
	zassert_equal(atomic_get(&early_expiries), 0, "%s: %ld timers expired early", what,
		      (long)atomic_get(&early_expiries));
	zassert_true(atomic_get(&max_late_us) <= (atomic_val_t)(MAX_LATE_MS * USEC_PER_MSEC),
		     "%s: a timer was %ld us late (limit %u ms)", what,
		     (long)atomic_get(&max_late_us), MAX_LATE_MS);
	zassert_equal(atomic_get(&isr_on_non_boot_cpu), 0,
		      "%s: timer ISR ran %ld times on non-boot CPU", what,
		      (long)atomic_get(&isr_on_non_boot_cpu));
}

/* Start @p entry on @p cpu. Cooperative, so that no time slice timeout gets in
 * the way of the deadlines under test.
 */
static k_tid_t start_worker(int cpu, k_thread_entry_t entry, void *arg)
{
	k_tid_t tid = k_thread_create(&worker_threads[cpu], worker_stacks[cpu], STACK_SIZE, entry,
				      arg, NULL, NULL, K_PRIO_COOP(1), 0, K_FOREVER);
	int ret = k_thread_cpu_pin(tid, cpu);

	zassert_equal(ret, 0, "k_thread_cpu_pin(%d) failed: %d", cpu, ret);
	k_thread_start(tid);

	return tid;
}

static void masked_request_worker(void *p1, void *p2, void *p3)
{
	struct deadline *d = &deadlines[0];

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (int i = 0; i < MASKED_ITERS; i++) {
		/* From here on, this CPU cannot take the timer interrupt. */
		unsigned int key = arch_irq_lock();
		bool expired;

		deadline_start(d, MASKED_REQUEST_MS);
		expired = deadline_wait(d);
		arch_irq_unlock(key);

		if (expired) {
			deadline_check(d, NULL);
		} else {
			(void)atomic_inc(&lost_deadlines);
			k_timer_stop(&d->timer);
		}
	}
	(void)atomic_set(&requests_done, 1);
}

static void busy_worker(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (atomic_get(&requests_done) == 0) {
		arch_nop();
	}
}

/**
 * @brief Verify a deadline set by a CPU that cannot take interrupts.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * CPU 1 masks its interrupts, and only then starts a timer that is due before
 * anything the boot CPU has armed. It keeps them masked until the timer expires.
 * The boot CPU must learn of the deadline and serve it, both from idle and while
 * it runs a thread.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_deadline_from_masked_secondary_cpu)
{
	if (arch_num_cpus() < 2U) {
		ztest_test_skip();
	}

	deadlines_reset();
	zassert_ok(k_thread_join(start_worker(1, masked_request_worker, NULL), K_SECONDS(60)));
	deadlines_verify("boot CPU idle");

	deadlines_reset();
	k_tid_t busy = start_worker(0, busy_worker, NULL);

	zassert_ok(k_thread_join(start_worker(1, masked_request_worker, NULL), K_SECONDS(60)));
	zassert_ok(k_thread_join(busy, K_SECONDS(5)));
	deadlines_verify("boot CPU busy");
}

/* Timers started while the boot CPU has its interrupts masked. CPU 1 starts
 * those in @p ms in this order, with one it stops again before the last of them
 * if @p stopped_ms is set. The boot CPU then starts its own. It unmasks its
 * interrupts after the 20 ms ones are due, and well before the 300 ms ones.
 */
static const struct delayed_case {
	const char *name;
	uint32_t ms[3];
	uint32_t stopped_ms;
	uint32_t boot_ms;
} delayed_cases[] = {
	{"earliest first", {20U, 300U, 600U}, 0U, 900U},
	{"earliest last", {600U, 300U, 20U}, 0U, 900U},
	{"earliest between", {600U, 20U, 300U}, 0U, 900U},
	{"earliest stopped", {600U, 300U, 900U}, 20U, 900U},
	{"boot CPU earlier", {900U, 600U, 900U}, 0U, 300U},
};

static void delayed_boot_worker(void *p1, void *p2, void *p3)
{
	const struct delayed_case *c = p1;
	unsigned int key = arch_irq_lock();

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	(void)atomic_set(&boot_cpu_ready, 1);
	while (atomic_get(&requests_done) == 0) {
		arch_nop();
	}
	deadline_start(&deadlines[3], c->boot_ms);
	k_busy_wait(BOOT_LOCK_US);
	boot_ready_cyc = k_cycle_get_32();
	arch_irq_unlock(key);
}

static void delayed_request_worker(void *p1, void *p2, void *p3)
{
	const struct delayed_case *c = p1;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (atomic_get(&boot_cpu_ready) == 0) {
		arch_nop();
	}

	deadline_start(&deadlines[0], c->ms[0]);
	deadline_start(&deadlines[1], c->ms[1]);
	if (c->stopped_ms != 0U) {
		k_timer_start(&owner_timer, K_MSEC(c->stopped_ms), K_NO_WAIT);
		k_timer_stop(&owner_timer);
	}
	deadline_start(&deadlines[2], c->ms[2]);
	(void)atomic_set(&requests_done, 1);
}

/**
 * @brief Verify that requests served late neither postpone nor lose a deadline.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * CPU 1 starts and stops timers while the boot CPU has its interrupts masked, so
 * the boot CPU learns of all of them at once, and only after the first one was
 * due or after setting an earlier deadline itself. Every timer must expire on
 * time, or as soon as the boot CPU can take interrupts, whatever order they were
 * started in.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_delayed_requests)
{
	if (arch_num_cpus() < 2U) {
		ztest_test_skip();
	}

	for (size_t i = 0; i < ARRAY_SIZE(delayed_cases); i++) {
		const struct delayed_case *c = &delayed_cases[i];

		deadlines_reset();

		k_tid_t boot = start_worker(0, delayed_boot_worker, (void *)c);

		zassert_ok(k_thread_join(start_worker(1, delayed_request_worker, (void *)c),
					 K_SECONDS(5)));
		zassert_ok(k_thread_join(boot, K_SECONDS(5)));

		for (int j = 0; j <= 3; j++) {
			if (deadline_wait(&deadlines[j])) {
				deadline_check(&deadlines[j], &boot_ready_cyc);
			} else {
				(void)atomic_inc(&lost_deadlines);
				k_timer_stop(&deadlines[j].timer);
			}
		}
		deadlines_verify(c->name);
	}
}

static void competing_worker(void *p1, void *p2, void *p3)
{
	int cpu = POINTER_TO_INT(p1);
	struct deadline *d = &deadlines[cpu];
	uint32_t rand = (uint32_t)cpu;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (atomic_get(&requests_done) == 0) {
		uint32_t ms = COMPETING_BOOT_MS;

		if (cpu != 0) {
			rand = (rand * 1103515245U) + 12345U;
			ms = 1U + ((rand >> 16) % COMPETING_MAX_MS);
		}

		deadline_start(d, ms);
		(void)k_timer_status_sync(&d->timer);
		deadline_check(d, NULL);
	}
}

/**
 * @brief Verify deadlines set by all CPUs at the same time.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * A worker on each CPU starts a timer and waits for it, over and over. Those of
 * the secondary CPUs are short, and those of the boot CPU too long to make up
 * for a deadline that got lost. Every timer must expire on time.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_competing_deadlines)
{
	unsigned int ncpus = MIN(arch_num_cpus(), (unsigned int)MAX_WORKERS);
	k_tid_t tids[MAX_WORKERS];

	if (ncpus < 2U) {
		ztest_test_skip();
	}

	deadlines_reset();
	for (unsigned int cpu = 0U; cpu < ncpus; cpu++) {
		tids[cpu] = start_worker((int)cpu, competing_worker, INT_TO_POINTER((int)cpu));
	}

	k_sleep(K_MSEC(COMPETING_TEST_MS));
	atomic_set(&requests_done, 1);

	for (unsigned int cpu = 0U; cpu < ncpus; cpu++) {
		zassert_ok(k_thread_join(tids[cpu], K_SECONDS(10)));
	}
	deadlines_verify("competing");
}

static void long_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	(void)atomic_set(&boot_cpu_ready, 1);
	k_busy_wait(HANDLER_MS * USEC_PER_MSEC);
	(void)atomic_set(&boot_cpu_ready, 0);
}

static void clock_reader_worker(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	/* Interrupts stay masked, so that only the boot CPU serves timers. */
	unsigned int key = arch_irq_lock();

	while (atomic_get(&boot_cpu_ready) == 0) {
		arch_nop();
	}
	while (atomic_get(&boot_cpu_ready) != 0) {
		(void)k_uptime_ticks();
	}
	arch_irq_unlock(key);
}

/**
 * @brief Verify that reading the time during a handler does not postpone a timer.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * CPU 1 keeps reading the uptime while the boot CPU runs a timer handler that
 * takes long. The boot CPU then arms the next deadline, which must account for
 * the ticks that went by in the handler.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 */
ZTEST(timer_single_owner, test_deadline_after_long_handler)
{
	if (arch_num_cpus() < 2U) {
		ztest_test_skip();
	}

	struct k_timer handler_timer;

	k_timer_init(&handler_timer, long_handler, NULL);
	deadlines_reset();

	k_tid_t tid = start_worker(1, clock_reader_worker, NULL);

	k_timer_start(&handler_timer, K_MSEC(20), K_NO_WAIT);
	deadline_start(&deadlines[0], HANDLER_MS + 100U);
	zassert_ok(k_thread_join(tid, K_SECONDS(5)));
	if (deadline_wait(&deadlines[0])) {
		deadline_check(&deadlines[0], NULL);
	} else {
		(void)atomic_inc(&lost_deadlines);
		k_timer_stop(&deadlines[0].timer);
	}
	(void)k_timer_cleanup(&handler_timer);
	deadlines_verify("after a long handler");
}

struct timeslice_ctx {
	atomic_t stop;
	atomic_t last_worker;
	atomic_t switches;
	atomic_t runs[2];
	atomic_t wrong_cpu;
};

static void timeslice_worker(void *p1, void *p2, void *p3)
{
	struct timeslice_ctx *ctx = p1;
	int idx = POINTER_TO_INT(p2);

	ARG_UNUSED(p3);

	if (current_cpu_id() != 1) {
		(void)atomic_inc(&ctx->wrong_cpu);
	}

	while (atomic_get(&ctx->stop) == 0) {
		atomic_val_t prev = atomic_set(&ctx->last_worker, (atomic_val_t)idx);

		(void)atomic_inc(&ctx->runs[idx]);
		if ((prev >= 0) && (prev != (atomic_val_t)idx)) {
			(void)atomic_inc(&ctx->switches);
		}
	}

	if (current_cpu_id() != 1) {
		(void)atomic_inc(&ctx->wrong_cpu);
	}
}

/**
 * @brief Verify preemptive timeslicing on a secondary CPU driven by CPU 0.
 *
 * @ingroup kernel_timer_single_owner_tests
 *
 * @details
 * Pin two equal-priority preemptible busy-spinning threads to CPU 1 so neither
 * voluntarily yields. With CONFIG_TIMER_SINGLE_OWNER and CONFIG_TIMESLICING,
 * CPU 0's timer tick must preempt CPU 1 via IPI and alternate execution
 * between both threads while all timer ISRs stay on CPU 0.
 *
 * @see CONFIG_TIMER_SINGLE_OWNER
 * @see CONFIG_TIMESLICING
 */
ZTEST(timer_single_owner, test_secondary_cpu_timeslicing)
{
	if (!IS_ENABLED(CONFIG_TIMESLICING) || (arch_num_cpus() < 2U)) {
		ztest_test_skip();
	}

	static struct timeslice_ctx ctx;
	k_tid_t tids[2];
	int prio = K_PRIO_PREEMPT(1);
	bool switched;

	atomic_set(&isr_on_boot_cpu, 0);
	atomic_set(&isr_on_non_boot_cpu, 0);
	atomic_set(&ctx.stop, 0);
	atomic_set(&ctx.last_worker, -1);
	atomic_set(&ctx.switches, 0);
	atomic_set(&ctx.runs[0], 0);
	atomic_set(&ctx.runs[1], 0);
	atomic_set(&ctx.wrong_cpu, 0);

	k_timer_start(&owner_timer, K_MSEC(PERIODIC_PERIOD_MS), K_MSEC(PERIODIC_PERIOD_MS));

	for (int i = 0; i < 2; i++) {
		int ret;

		tids[i] = k_thread_create(&worker_threads[i], worker_stacks[i], STACK_SIZE,
					  timeslice_worker, &ctx, INT_TO_POINTER(i), NULL, prio, 0,
					  K_FOREVER);

		ret = k_thread_cpu_pin(tids[i], 1);
		zassert_equal(ret, 0, "k_thread_cpu_pin(1) failed for worker %d: %d", i, ret);
	}

	k_thread_start(tids[0]);
	k_thread_start(tids[1]);

	switched = WAIT_FOR(atomic_get(&ctx.switches) >= MIN_TIMESLICE_SWITCHES, 2000000,
			    k_sleep(K_MSEC(5)));

	atomic_set(&ctx.stop, 1);

	int join_ret[2];

	for (int i = 0; i < 2; i++) {
		join_ret[i] = k_thread_join(tids[i], K_MSEC(2000));
		if (join_ret[i] != 0) {
			k_thread_abort(tids[i]);
		}
	}

	k_timer_stop(&owner_timer);

	for (int i = 0; i < 2; i++) {
		zassert_equal(join_ret[i], 0, "timeslice worker %d did not exit", i);
	}

	zassert_equal(atomic_get(&ctx.wrong_cpu), 0, "timeslice worker ran off CPU 1");
	zassert_true(atomic_get(&ctx.runs[0]) > 0, "timeslice worker 0 never ran");
	zassert_true(atomic_get(&ctx.runs[1]) > 0, "timeslice worker 1 never ran");
	zassert_true(switched, "expected >= %d timeslice switches on CPU 1, got %ld",
		     MIN_TIMESLICE_SWITCHES, (long)atomic_get(&ctx.switches));
	zassert_equal(atomic_get(&isr_on_non_boot_cpu), 0,
		      "timer ISR ran %ld times on non-boot CPU",
		      (long)atomic_get(&isr_on_non_boot_cpu));
	zassert_true(atomic_get(&isr_on_boot_cpu) > 0, "expected timer ISRs on boot CPU");
}

ZTEST_SUITE(timer_single_owner, NULL, NULL, timer_single_owner_before, timer_single_owner_after,
	    NULL);
