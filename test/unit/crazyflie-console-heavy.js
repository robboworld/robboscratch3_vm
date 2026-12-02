const fs = require('fs');
const path = require('path');
const test = require('tap').test;
const babel = require('@babel/core');

const DCA_SRC = path.resolve(__dirname, '../../../RobboScratch3_DeviceControlAPI/src');
const moduleCache = {};

/**
 * Transpile a DCA ES module (and its relative imports) to CommonJS.
 * @param {string} filePath absolute path
 * @returns {object} module exports
 */
const loadDcaModule = function (filePath) {
    const resolved = filePath.endsWith('.js') ? filePath : `${filePath}.js`;
    if (moduleCache[resolved]) return moduleCache[resolved].exports;
    const source = fs.readFileSync(resolved, 'utf8');
    const {code} = babel.transformSync(source, {
        filename: resolved,
        presets: [['@babel/preset-env', {modules: 'commonjs', targets: {node: 'current'}}]]
    });
    const module = {exports: {}};
    moduleCache[resolved] = module;
    const localRequire = spec => (spec.startsWith('.') ?
        loadDcaModule(path.resolve(path.dirname(resolved), spec)) :
        require(spec)); // eslint-disable-line global-require
    // eslint-disable-next-line no-new-func
    const fn = new Function('module', 'exports', 'require', code);
    fn(module, module.exports, localRequire);
    return module.exports;
};

const CrazyflieSession = loadDcaModule(path.join(DCA_SRC, 'crazyflie/session.js')).default;

// An AI-deck copter: the GAP8 app prints to the console over the radio (02.12.2026, channel 67)
const CONSOLE = [0x00, 0x4c, 0x32, 0x30, 0x69]; // "L20i"
const CONSOLE_SAFELINK = [0x04, 0x43, 0x50, 0x58, 0x3a]; // "CPX:" with a link bit set
const TELEMETRY = [0x52, 0x00, 0x01, 0x02, 0x03, 0x00, 0x00, 0x00, 0x00];
const EMPTY = [0xf3];

/**
 * Link stub: every packet takes the next queued reply (the copter's downlink queue), then empty ACKs.
 * @param {Array<Array<number>>} replies queued downlink packets
 * @returns {object} fake CrazyradioLink
 */
const makeQueuedLink = function (replies) {
    const queue = replies.slice();
    const sent = [];
    const send = packet => {
        sent.push(Array.from(new Uint8Array(packet)));
        const next = queue.length ? queue.shift() : EMPTY;
        return Promise.resolve({state: true, data: new Uint8Array(next)});
    };
    return {
        sent,
        isOpen: () => true,
        open: () => Promise.resolve(true),
        close: () => Promise.resolve({reason: 'closed'}),
        flushQueue: () => {},
        getStats: () => ({}),
        sendPacket: send,
        sendPacketUrgent: send
    };
};

test('drain: after a console packet the queue is read on until it is empty', t => {
    const link = makeQueuedLink([CONSOLE_SAFELINK, TELEMETRY, CONSOLE, TELEMETRY]);
    const session = new CrazyflieSession({link});
    const generation = session._pollGeneration;
    return session._drainConsoleQueue({state: true, data: new Uint8Array(CONSOLE)}, generation).then(() => {
        t.equal(link.sent.length, 5, 'four queued packets and the empty reply that ends the drain');
        t.end();
    });
});

test('drain: a copter without console traffic is polled as before', t => {
    const link = makeQueuedLink([TELEMETRY, TELEMETRY]);
    const session = new CrazyflieSession({link});
    return session._drainConsoleQueue({state: true, data: new Uint8Array(TELEMETRY)}, session._pollGeneration)
        .then(() => {
            t.equal(link.sent.length, 0, 'no extra polls after a telemetry packet');
            t.end();
        });
});

test('drain: the budget per tick is limited', t => {
    const flood = [];
    for (let i = 0; i < 40; i++) flood.push(CONSOLE);
    const link = makeQueuedLink(flood);
    const session = new CrazyflieSession({link});
    return session._drainConsoleQueue({state: true, data: new Uint8Array(CONSOLE)}, session._pollGeneration)
        .then(() => {
            t.equal(link.sent.length, 16);
            t.end();
        });
});

test('control response: found behind console lines, a late reply to the previous command is skipped', t => {
    const resetReply = [0x51, 0x05, 0xb9, 0x00];
    const createReply = [0x51, 0x06, 0x00, 0x00];
    const backlog = [resetReply];
    for (let i = 0; i < 30; i++) backlog.push(i % 2 ? CONSOLE : CONSOLE_SAFELINK);
    backlog.push(createReply);
    const link = makeQueuedLink(backlog);
    const session = new CrazyflieSession({link});
    const create = new Uint8Array([0x51, 0x06, 0x00, 0x07, 0x00]).buffer;
    return session._sendControlPacket(create, [0x51]).then(data => {
        t.same(Array.from(data), createReply, 'the reply to this command, not the reset reply');
        t.end();
    });
});

test('control response: without console traffic the attempt budget still ends the wait', t => {
    const link = makeQueuedLink([]);
    const session = new CrazyflieSession({link});
    const start = new Uint8Array([0x51, 0x03, 0x00, 0x0a]).buffer;
    return session._sendControlPacket(start, [0x51]).then(() => {
        t.fail('no reply expected');
        t.end();
    }, error => {
        t.match(String(error && error.message), /control response did not arrive/);
        t.end();
    });
});
