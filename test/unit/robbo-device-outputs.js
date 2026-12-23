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

test('Arduino RGB routes colors only after three distinct PWM pins are configured', t => {
    const runtime = new (require('events').EventEmitter)();
    const calls = [];
    runtime.ACA = {setAnalogPin: (pin, level) => calls.push([pin, level])};
    const blocks = new Arduino(runtime);
    const ops = blocks.getPrimitives();
    const setup = (r, g, b) => ops.newcat_rgb_pins.call(blocks, {RED_PIN: r, GREEN_PIN: g, BLUE_PIN: b});
    const color = (r, g, b) => ops.newcat_rgb_color.call(blocks, {RED: r, GREEN: g, BLUE: b});
    color(255, 0, 0);
    setup('3', '5', '6');
    t.same(calls, []);
    for (const rgb of [[255, 0, 0], [0, 255, 0], [0, 0, 255], [0, 0, 0]]) {
        color(...rgb);
        t.same(calls.splice(0), [[3, rgb[0]], [5, rgb[1]], [6, rgb[2]]]);
    }
    setup(11, 10, 9);
    color(-1, '12.8', 290);
    t.same(calls.splice(0), [[11, 0], [10, 13], [9, 255]]);
    setup(3, 3, 6);
    color(1, 2, 3);
    setup(2, 5, 6);
    color(1, 2, 3);
    setup(3, 5, 6);
    runtime.emit('PROJECT_LOADED');
    color(1, 2, 3);
    t.same(calls, []);
    t.end();
});
