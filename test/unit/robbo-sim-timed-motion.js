const {test} = require('tap');
const Robot = require('../../src/blocks/scratch3_robot');

const setup = () => {
    const target = {
        sprite: {name: 'Robbo Robot'},
        x: 0, y: 0, direction: 90,
        setXY (x, y) { this.x = x; this.y = y; },
        setDirection (direction) { this.direction = direction; },
        isTouchingColor: () => false
    };
    const runtime = {
        currentMSecs: 0, threadStepIntervalMs: 4, targets: [target],
        on: () => {},
        RCA: {
            registerRobotIsScratchduinoCallback: () => {},
            registerRobotIsRobboCallback: () => {}
        }
    };
    const robot = new Robot(runtime);
    runtime.sim_ac = true;
    const util = {target, stackFrame: {}, yield: () => {}};
    const run = (now, seconds = 0.04) => {
        runtime.currentMSecs = now;
        robot.robot_motors_on_for_seconds({SECONDS: seconds}, util);
    };
    return {robot, target, runtime, run, util};
};

test('Timed robot motion has the same distance after delayed ticks', t => {
    for (const ticks of [[0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40], [0, 56, 70, 90]]) {
        const {target, runtime, run} = setup();
        for (const tick of ticks) run(tick);
        t.ok(Math.abs(target.x - 6.3) < 1e-9);
        t.equal(runtime.going, false);
    }
    t.end();
});

test('Stop cancels pending simulation steps, including after a long pause', t => {
    for (const stop of ['robot_motors_off', '_onProjectStopAll']) {
        const {target, robot, runtime, run, util} = setup();
        run(0);
        run(1000);
        t.equal(util.stackFrame.motion.done, 4);
        const x = target.x;
        robot[stop]({}, util);
        run(1010);
        t.equal(target.x, x);
        t.equal(runtime.going, false);
    }
    t.end();
});

test('Timed simulation keeps its initial step and rounds once per command', t => {
    const {runtime, run, util} = setup();
    run(0, 0.011);
    runtime.threadStepIntervalMs = 1;
    run(10);
    t.equal(util.stackFrame.motion.done, 2);
    t.ok(runtime.going);
    run(11);
    t.equal(util.stackFrame.motion.done, 3);
    t.equal(runtime.going, false);
    t.end();
});

test('A replacement command cancels the previous motion without stopping the new one', t => {
    const {runtime, robot, target, run, util} = setup();
    run(0);
    run(8);
    const replacement = {target, stackFrame: {}, yield: () => {}};
    robot.robot_motors_on_for_seconds({SECONDS: 0.008}, replacement);
    run(40);
    t.equal(util.stackFrame.motion.done, 2);
    t.ok(runtime.going);
    robot.robot_motors_on_for_seconds({SECONDS: 0.008}, replacement);
    t.equal(replacement.stackFrame.motion.done, 2);
    t.equal(runtime.going, false);
    t.end();
});

test('Physical robot still receives power and stop through RCA', t => {
    const {runtime, run, util} = setup();
    runtime.sim_ac = false;
    const commands = [];
    Object.assign(runtime.RCA, {
        isRobotReadyToAcceptCommand: () => true,
        setRobotPower: (...args) => commands.push(args),
        unblock_A_CommandQueue: () => {}
    });
    run(0);
    util.stackFrame.timer.timeElapsed = () => 40;
    run(40);
    t.same(commands, [[32, 32, 0], [0, 0, 0]]);
    t.end();
});
