const {test} = require('tap');
const Arduino = require('../../src/blocks/scratch3_newcat');
const Laboratory = require('../../src/blocks/scratch3_laboratory');

test('Arduino converts dropdown and reporter levels to one bit', t => {
    const calls = [];
    const blocks = new Arduino({ACA: {setDigitalPin: (...args) => calls.push(args)}});
    for (const level of ['0', '1', -1, 2, '0.5', 'text', 0]) {
        blocks.newcat_set_dig({PIN: '6', HIGH_LOW: level});
    }
    t.same(calls, [[6, 0], [6, 1], [6, 1], [6, 1], [6, 1], [6, 0], [6, 0]]);
    t.end();
});

test('Laboratory rounds and clamps PWM while keeping the next command usable', t => {
    const calls = [];
    const blocks = new Laboratory({LCA: {
        isLabReadyToAcceptCommand: () => true,
        setDigitalPWM: (...args) => calls.push(args),
        unblock_A_CommandQueue: () => {}
    }});
    for (const value of [-1, 0, '127.5', 255, 256, 'text', 42]) {
        blocks.lab_digital_pin_set_pwm_value({LAB_DIGITAL_PIN: 'D6', PWM_VALUE: value});
    }
    t.same(calls, [0, 0, 128, 255, 255, 0, 42].map(value => ['D6', value, 0]));
    t.end();
});

test('Arduino v3 uses D9 for both Echo inputs, including legacy projects', t => {
    const calls = [];
    const blocks = new Arduino({ACA: {set_sonic: (...args) => calls.push(args)}});
    const primitives = blocks.getPrimitives();
    primitives.newcat_go_sonic.call(blocks, {SOSONIC: '2', PIN2: 0});
    primitives.newcat_go_sonic.call(blocks, {SOSONIC: 3, PIN2: 10});
    primitives.newcat_go_sonic_d9.call(blocks, {SOSONIC: '3'});
    primitives.newcat_go_sonic_d9.call(blocks, {SOSONIC: 4});
    t.same(calls, [[2, 9], [3, 9], [3, 9]]);
    t.end();
});
