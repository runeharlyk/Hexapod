// Host tests for the mode decision MotionService's control task runs on each mode it takes: each test
// replays one interleaving of explicit modes, animation borrows and hand-backs in the order they arrive.

#include <unity.h>

#include <initializer_list>
#include <animation/mode_arbiter.h>

namespace {

using D = ModeArbiterDecision;
using M = MOTION_STATE;
using K = ModeMsgKind;

// MotionService's arbiter state, updated exactly as handleInputMode executes a decision.
struct Robot {
    M mode;
    bool borrowed = false;
    M previous = M::STAND;
};

D deliver(Robot &r, M requested, K kind, bool busy) {
    const D d = decideMode({r.mode, r.borrowed, r.previous, requested, kind, busy});
    r.borrowed = d.borrowed;
    r.previous = d.previous;
    if (d.action == D::APPLY) r.mode = d.mode;
    return d;
}

D explicitMode(Robot &r, M mode, bool busy) { return deliver(r, mode, K::REQUEST, busy); }
D borrow(Robot &r, bool busy) { return deliver(r, M::ANIMATE, K::BORROW, busy); }
D handback(Robot &r, bool busy = false) { return deliver(r, r.previous, K::HANDBACK, busy); }
D applied(Robot &r, M mode) { return deliver(r, mode, K::APPLIED, false); }

void assertMode(M expected, M actual) { TEST_ASSERT_EQUAL_INT((int)expected, (int)actual); }

} // namespace

void setUp() {}
void tearDown() {}

void test_two_quick_plays_from_stand_keep_stand_as_the_hand_back() {
    Robot r {M::STAND};
    D d = borrow(r, true);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_TRUE(r.borrowed);
    assertMode(M::STAND, r.previous);

    // The second play saw STAND on the adapter task before the first borrow landed.
    d = borrow(r, true);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    TEST_ASSERT_FALSE(d.cancelPending);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_TRUE(r.borrowed);
    assertMode(M::STAND, r.previous);

    d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::STAND, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);
}

void test_an_explicit_walk_queued_ahead_of_the_borrow_becomes_the_hand_back() {
    Robot r {M::STAND};
    D d = explicitMode(r, M::WALK, true);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    TEST_ASSERT_TRUE(d.cancelPending);
    assertMode(M::WALK, r.mode);

    d = borrow(r, false);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::ANIMATE, r.mode);
    assertMode(M::WALK, r.previous);

    handback(r);
    assertMode(M::WALK, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);
}

void test_deactivated_during_the_load_refuses_the_borrow_and_restates() {
    Robot r {M::STAND};
    D d = explicitMode(r, M::DEACTIVATED, true);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    TEST_ASSERT_TRUE(d.cancelPending);

    d = borrow(r, true);
    TEST_ASSERT_EQUAL_INT(D::RESTATE, d.action);
    assertMode(M::DEACTIVATED, d.mode);
    TEST_ASSERT_TRUE(d.cancelPending);
    TEST_ASSERT_FALSE(d.requestLeave);
    assertMode(M::DEACTIVATED, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);
}

void test_a_hand_back_while_sticky_is_ignored() {
    Robot r {M::STAND};
    explicitMode(r, M::ANIMATE, false);
    TEST_ASSERT_FALSE(r.borrowed);

    const D d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::IGNORE, d.action);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_FALSE(d.cancelPending);
    TEST_ASSERT_FALSE(d.requestLeave);
}

void test_a_hand_back_after_an_explicit_stand_left_animate_is_ignored() {
    Robot r {M::WALK};
    borrow(r, true);
    // The play has finished and the hand-back is queued when an explicit STAND arrives first.
    D d = explicitMode(r, M::STAND, false);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::STAND, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);

    d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::IGNORE, d.action);
    assertMode(M::STAND, r.mode);
}

void test_an_explicit_stand_mid_play_leaves_through_exit() {
    Robot r {M::WALK};
    borrow(r, true);
    D d = explicitMode(r, M::STAND, true);
    TEST_ASSERT_EQUAL_INT(D::GRACEFUL_LEAVE, d.action);
    TEST_ASSERT_TRUE(d.requestLeave);
    TEST_ASSERT_FALSE(d.cancelPending);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_TRUE(r.borrowed);
    assertMode(M::STAND, r.previous);

    // Exit has eased the legs home; the hand-back delivers the mode that was asked for.
    d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::STAND, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);

    // A sticky ANIMATE mid-play leaves the same way.
    Robot sticky {M::ANIMATE};
    d = explicitMode(sticky, M::WALK_NN, true);
    TEST_ASSERT_EQUAL_INT(D::GRACEFUL_LEAVE, d.action);
    TEST_ASSERT_TRUE(sticky.borrowed);
    assertMode(M::WALK_NN, sticky.previous);
}

void test_cutting_modes_mid_play_apply_at_once() {
    for (M cut : {M::DEACTIVATED, M::IDLE}) {
        Robot r {M::STAND};
        borrow(r, true);
        const D d = explicitMode(r, cut, true);
        TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
        TEST_ASSERT_TRUE(d.cancelPending);
        TEST_ASSERT_FALSE(d.requestLeave);
        assertMode(cut, r.mode);
        TEST_ASSERT_FALSE(r.borrowed);
        TEST_ASSERT_EQUAL_INT(D::IGNORE, handback(r).action);
        assertMode(cut, r.mode);
    }
}

void test_an_explicit_animate_while_borrowed_becomes_sticky() {
    Robot r {M::STAND};
    borrow(r, true);
    D d = explicitMode(r, M::ANIMATE, true);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    TEST_ASSERT_FALSE(d.cancelPending);
    TEST_ASSERT_FALSE(d.requestLeave);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);

    d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::IGNORE, d.action);
    assertMode(M::ANIMATE, r.mode);
}

void test_a_sticky_animate_holding_a_posed_joint_leg_leaves_gracefully() {
    // The player is idle, but a puppeteer pose holds a leg in joint angles, so the runner is busy.
    Robot r {M::ANIMATE};
    D d = explicitMode(r, M::STAND, true);
    TEST_ASSERT_EQUAL_INT(D::GRACEFUL_LEAVE, d.action);
    TEST_ASSERT_TRUE(d.requestLeave);
    TEST_ASSERT_FALSE(d.cancelPending);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_TRUE(r.borrowed);
    assertMode(M::STAND, r.previous);

    d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::STAND, r.mode);
}

void test_a_hand_back_while_busy_is_ignored_until_asked_again() {
    // The play finished and the hand-back was queued, then a chained play made the runner busy.
    Robot r {M::STAND};
    borrow(r, true);
    D d = handback(r, true);
    TEST_ASSERT_EQUAL_INT(D::IGNORE, d.action);
    TEST_ASSERT_FALSE(d.cancelPending);
    TEST_ASSERT_FALSE(d.requestLeave);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_TRUE(r.borrowed);
    assertMode(M::STAND, r.previous);

    // The chained play ends; the control task asks again.
    d = handback(r);
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::STAND, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);
}

void test_an_applied_report_is_never_taken_as_a_request() {
    // MotionService reports the mode a borrow or hand-back produced as APPLIED on the same bus; were
    // it decided, an APPLIED STAND trailing a hand-back would end a later sticky ANIMATE.
    Robot r {M::STAND};
    borrow(r, true);
    D d = applied(r, M::ANIMATE);
    TEST_ASSERT_EQUAL_INT(D::IGNORE, d.action);
    TEST_ASSERT_FALSE(d.cancelPending);
    TEST_ASSERT_FALSE(d.requestLeave);
    TEST_ASSERT_TRUE(r.borrowed);
    assertMode(M::STAND, r.previous);

    explicitMode(r, M::ANIMATE, false);
    d = applied(r, M::STAND);
    TEST_ASSERT_EQUAL_INT(D::IGNORE, d.action);
    assertMode(M::ANIMATE, r.mode);
    TEST_ASSERT_FALSE(r.borrowed);

    Robot off {M::DEACTIVATED};
    TEST_ASSERT_EQUAL_INT(D::IGNORE, applied(off, M::STAND).action);
    assertMode(M::DEACTIVATED, off.mode);
}

// An explicit STAND or walking mode from an IDLE whose servos were written borrows ANIMATE, whose puppet path eases
// them home, with the mode asked for as the hand-back; from an IDLE that wrote nothing it applies at once, and
// DEACTIVATED and an explicit, sticky ANIMATE apply at once whatever the servos hold.
void test_a_mode_from_an_idle_with_written_servos_eases_through_animate() {
    for (const M requested : {M::STAND, M::WALK, M::WALK_NN}) {
        D d = decideMode({M::IDLE, false, M::STAND, requested, K::REQUEST, false, true});
        TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
        assertMode(M::ANIMATE, d.mode);
        TEST_ASSERT_TRUE(d.borrowed);
        assertMode(requested, d.previous);

        d = decideMode({M::IDLE, false, M::STAND, requested, K::REQUEST, false, false});
        TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
        assertMode(requested, d.mode);
        TEST_ASSERT_FALSE(d.borrowed);
    }
    for (const M requested : {M::DEACTIVATED, M::ANIMATE}) {
        const D d = decideMode({M::IDLE, false, M::STAND, requested, K::REQUEST, false, true});
        TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
        assertMode(requested, d.mode);
        TEST_ASSERT_FALSE(d.borrowed);
    }
}

// The policy walks the default stance alone, so an explicit WALK_NN in the crab is refused from every mode, the mode
// restated so the client learns the answer, and never becomes a hand-back target; outside the crab it applies.
void test_walk_nn_in_the_crab_is_refused_and_the_mode_restated() {
    for (const M current : {M::STAND, M::WALK, M::IDLE, M::ANIMATE, M::DEACTIVATED}) {
        for (const bool idleHeld : {false, true}) {
            const D d = decideMode({current, false, M::STAND, M::WALK_NN, K::REQUEST, true, idleHeld, true});
            TEST_ASSERT_EQUAL_INT(D::RESTATE, d.action);
            assertMode(current, d.mode);
            TEST_ASSERT_FALSE(d.borrowed);
            assertMode(M::STAND, d.previous);
            TEST_ASSERT_FALSE(d.requestLeave);
        }
    }
    const D d = decideMode({M::STAND, false, M::STAND, M::WALK_NN, K::REQUEST, false, false, false});
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::WALK_NN, d.mode);
}

// No gait was made for the main board's legs, so a walk is refused there from every mode and never becomes a hand-back
// target, while a stand applies.
void test_a_walk_on_legs_without_a_gait_is_refused_and_the_mode_restated() {
    for (const M current : {M::STAND, M::IDLE, M::ANIMATE, M::DEACTIVATED}) {
        for (const M requested : {M::WALK, M::WALK_NN}) {
            const D d = decideMode({current, false, M::STAND, requested, K::REQUEST, true, false, false, false});
            TEST_ASSERT_EQUAL_INT(D::RESTATE, d.action);
            assertMode(current, d.mode);
            assertMode(M::STAND, d.previous);
        }
    }
    const D d = decideMode({M::IDLE, false, M::STAND, M::STAND, K::REQUEST, false, false, false, false});
    TEST_ASSERT_EQUAL_INT(D::APPLY, d.action);
    assertMode(M::STAND, d.mode);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_two_quick_plays_from_stand_keep_stand_as_the_hand_back);
    RUN_TEST(test_a_mode_from_an_idle_with_written_servos_eases_through_animate);
    RUN_TEST(test_an_explicit_walk_queued_ahead_of_the_borrow_becomes_the_hand_back);
    RUN_TEST(test_deactivated_during_the_load_refuses_the_borrow_and_restates);
    RUN_TEST(test_a_hand_back_while_sticky_is_ignored);
    RUN_TEST(test_a_hand_back_after_an_explicit_stand_left_animate_is_ignored);
    RUN_TEST(test_an_explicit_stand_mid_play_leaves_through_exit);
    RUN_TEST(test_cutting_modes_mid_play_apply_at_once);
    RUN_TEST(test_an_explicit_animate_while_borrowed_becomes_sticky);
    RUN_TEST(test_a_sticky_animate_holding_a_posed_joint_leg_leaves_gracefully);
    RUN_TEST(test_a_hand_back_while_busy_is_ignored_until_asked_again);
    RUN_TEST(test_an_applied_report_is_never_taken_as_a_request);
    RUN_TEST(test_walk_nn_in_the_crab_is_refused_and_the_mode_restated);
    RUN_TEST(test_a_walk_on_legs_without_a_gait_is_refused_and_the_mode_restated);
    return UNITY_END();
}
