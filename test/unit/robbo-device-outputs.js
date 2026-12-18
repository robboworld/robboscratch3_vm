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

test('Laboratory LED groups preserve unselected outputs and map every switch', t => {
    const calls = [];
    let ready = false;
    const blocks = new Laboratory({LCA: {
        isLabReadyToAcceptCommand: () => ready,
        block_A_CommandQueue: () => calls.push('blocked'),
        unblock_A_CommandQueue: () => calls.push('ready'),
        setLedGroups: (...args) => calls.push(args)
    }});
    const pattern = (row, colors, group = 'all') => blocks.lab_led_pattern({ROW: row, COLORS: colors, GROUP: group},
        {yield: () => calls.push('yield')});
    pattern('10000000', '001');
    t.same(calls.splice(0), ['blocked', 'yield']);
    ready = true;
    for (const group of ['row', 'colors', 'all', 'invalid']) {
        pattern('00000000', '000', group);
    }
    t.same(calls.splice(0), [[0, null, 0], 'ready', [null, 0, 0], 'ready', [0, 0, 0], 'ready']);
    pattern('10000000', '111', 'row');
    pattern('11111111', '010', 'colors');
    t.same(calls.splice(0), [[1, null, 0], 'ready', [null, 2, 0], 'ready']);
    for (let i = 0; i < 8; i++) {
        pattern('0'.repeat(i) + '1' + '0'.repeat(7 - i), i.toString(2).padStart(3, '0'));
        t.same(calls.splice(0), [[1 << i, i, 0], 'ready']);
    }
    pattern('11111111', '111');
    pattern('00000000', '000');
    pattern('101', '000');
    pattern('00000000', '1x0');
    t.same(calls, [[255, 7, 0], 'ready', [0, 0, 0], 'ready']);
    t.end();
});

test('Laboratory single LED menu accepts reporters and retains the legacy commands', t => {
    const calls = [];
    let ready = true;
    const blocks = new Laboratory({LCA: {
        isLabReadyToAcceptCommand: () => ready,
        block_A_CommandQueue: () => calls.push('blocked'),
        unblock_A_CommandQueue: () => calls.push('ready'),
        turnLedOn: pin => calls.push(['on', pin]),
        turnLedOff: pin => calls.push(['off', pin]),
        turnColorLedOn: color => calls.push(['on', color]),
        turnColorLedOff: color => calls.push(['off', color])
    }});
    const ops = blocks.getPrimitives();
    const set = (STATE, LED) => ops.lab_led_set.call(blocks, {STATE, LED}, {yield: () => calls.push('yield')});
    for (const state of ['on', 'off']) {
        for (const led of [0, '1', 2, 3, 4, 5, 6, '7', 'green', 'yellow', 'red']) {
            set(state, led);
            const color = isNaN(Number(led));
            const expected = calls.splice(0);
            t.same(expected, [[state, color ? led : Number(led)], 'ready']);
            const legacy = color ? 'lab_color_led_turn_' : 'lab_led_turn_';
            ops[legacy + state].call(blocks, color ? {LED_COLORS: led} : {LED_NUMS: led});
            t.same(calls.splice(0), expected);
        }
    }
    for (const invalid of [-1, 8, 1.5, 'blue', '', null]) set('on', invalid);
    set('unknown', 0);
    t.same(calls, []);
    ready = false;
    set('on', 'green');
    t.same(calls, ['blocked', 'yield']);
    t.end();
});

test('Laboratory level only changes when a new number of lights is needed', t => {
    const masks = [];
    const blocks = new Laboratory({LCA: {
        isLevelShown: mask => masks[masks.length - 1] === mask,
        showLevel: mask => masks.push(mask),
        isLabReadyToAcceptCommand: () => true,
        unblock_A_CommandQueue: () => {}
    }});
    for (const LEVEL of [-5, 0, '25', 50, 51, 100, 120]) blocks.showLevel({LEVEL});
    t.same(masks, [0, 3, 15, 255]);
    t.end();
});

test('Laboratory sensor hats only react to a crossing with a valid baseline', t => {
    let value = 80;
    const lab = {getSensorData: () => value, isLaboratoryConnected: () => value >= 0,
        ConnectedLaboratories: [{}]};
    const blocks = new Laboratory({LCA: lab});
    const util = {target: {}, thread: {topBlock: 'slider'}};
    const sample = (n, limit = 60) => {
        value = n;
        return blocks.whenSensor({SENSOR: 'slider', DIRECTION: 'ABOVE', LIMIT: limit}, util);
    };
    t.same([sample(80), sample(60), sample(61), sample(80), sample(-1), sample(90)],
        [false, false, true, false, false, false]);
    t.notOk(sample(90, 50));
    sample(30);
    lab.ConnectedLaboratories[0] = {};
    t.notOk(sample(80));
    t.end();
});

test('Laboratory v3 button dispatch, note range, interruption and stop', t => {
    const calls = [];
    const handlers = {};
    let ready = false;
    const lab = {
        hasLabV3: () => ready,
        isLabReadyToAcceptCommand: () => true,
        unblock_A_CommandQueue: () => {},
        resetLabEvents: () => calls.push('reset'),
        stopLabSound: () => calls.push('stop'),
        playTimedNote: (index, ms) => {
            calls.push([index, ms]);
            lab.noteToken = {};
            return lab.noteToken;
        }
    };
    const blocks = new Laboratory({LCA: lab, startHats: (...a) => calls.push(a),
        on: (name, fn) => { handlers[name] = fn; }});
    t.ok(blocks.getHats().lab_when_button.restartExistingThreads, 'successive presses retrigger a note');
    lab.onButton(3, true);
    lab.onButton(3, false);
    const frame = () => ({
        stackFrame: {}, stackTimerNeedsInit () { return !this.started; },
        startStackTimer () { this.started = true; }, stackTimerFinished: () => false,
        yield: () => calls.push('wait')
    });
    const first = frame();
    blocks.timedNote({PITCH: 69, SECONDS: 0.5}, first);
    ready = true;
    blocks.timedNote({PITCH: 69, SECONDS: 0.5}, first);
    blocks.timedNote({PITCH: 105, SECONDS: 12}, frame());
    blocks.timedNote({}, first);
    handlers.PROJECT_STOP_ALL();
    t.same(calls, [
        ['lab_when_button', {BUTTON: '3', ACTION: 'DOWN'}],
        ['lab_when_button', {BUTTON: '3', ACTION: 'UP'}],
        [9, 500], 'wait', [24, 10000], 'wait', 'reset', 'stop'
    ]);
    t.end();
});
