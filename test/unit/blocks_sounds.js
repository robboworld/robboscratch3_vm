const test = require('tap').test;
const Sound = require('../../src/blocks/scratch3_sound');
let playedSound;

const blocks = new Sound();
const util = {
    target: {
        sprite: {
            sounds: [
                {name: 'first name', soundId: 'first soundId'},
                {name: 'second name', soundId: 'second soundId'},
                {name: 'third name', soundId: 'third soundId'},
                {name: '6', soundId: 'fourth soundId'}
            ],
            soundBank: {
                playSound: (target, soundId) => (playedSound = soundId)
            }
        }
    }
};

test('playSound with a name string works', t => {
    const args = {SOUND_MENU: 'second name'};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'second soundId');
    t.end();
});

test('playSound with a number string works 1-indexed', t => {
    let args = {SOUND_MENU: '5'};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'first soundId');

    args = {SOUND_MENU: '1'};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'first soundId');

    args = {SOUND_MENU: '0'};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'fourth soundId');
    t.end();
});

test('playSound with a number works 1-indexed', t => {
    let args = {SOUND_MENU: 5};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'first soundId');

    args = {SOUND_MENU: 1};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'first soundId');

    args = {SOUND_MENU: 0};
    blocks.playSound(args, util);
    t.strictEqual(playedSound, 'fourth soundId');
    t.end();
});

test('playSound prioritizes sound index if given a number', t => {
    const args = {SOUND_MENU: 6};
    blocks.playSound(args, util);
    // Ignore the sound named '6', wrapClamp to the second instead
    t.strictEqual(playedSound, 'second soundId');
    t.end();
});

test('playSound prioritizes sound name if given a string', t => {
    const args = {SOUND_MENU: '6'};
    blocks.playSound(args, util);
    // Use the sound named '6', which is the fourth
    t.strictEqual(playedSound, 'fourth soundId');
    t.end();
});

// One shared player. Starting a new playback resolves the previous one, like scratch-audio.
const makeReceivers = () => {
    const sound = new Sound();
    let finish = () => {};
    const sprite = {
        sounds: [{name: 'signal', soundId: 'id'}],
        soundBank: {
            playSound: () => {
                finish();
                return new Promise(resolve => {
                    finish = resolve;
                });
            },
            stopAllSounds: () => finish()
        }
    };
    const broadcast = {};
    const receiver = id => ({
        target: {id, sprite},
        thread: {broadcast, topBlock: 'receive', peekStack: () => 'play'}
    });
    sound.runtime = {targets: [receiver('original').target]};
    const args = {SOUND_MENU: 'signal'};
    return {
        sound,
        receiver,
        wait: u => sound.playSoundAndWait(args, u),
        start: u => sound.playSound(args, u),
        finish: () => finish()
    };
};

test('broadcast receivers wait for the last clone playing the same sound', async t => {
    const {wait, receiver, finish} = makeReceivers();
    const stopped = [];
    const handlers = ['original', 'clone1', 'clone2'].map(id =>
        wait(receiver(id)).then(() => stopped.push(id))
    );
    await new Promise(resolve => setImmediate(resolve));
    t.same(stopped, [], 'no receiver reached stop all early');
    finish();
    await Promise.all(handlers);
    t.same(stopped.sort(), ['clone1', 'clone2', 'original']);
});

test('other sends, handlers and later turns still interrupt an earlier sound', async t => {
    for (const change of [{broadcast: {}}, {topBlock: 'other'}, {peekStack: () => 'elsewhere'}, null]) {
        const {wait, receiver, finish} = makeReceivers();
        const first = wait(receiver('original'));
        const clone = receiver('clone');
        if (change) Object.assign(clone.thread, change);
        else await Promise.resolve();
        const second = wait(clone);
        t.not(first, second);
        let resumed = false;
        first.then(() => {
            resumed = true;
        });
        await new Promise(resolve => setImmediate(resolve));
        t.ok(resumed, 'previous wait ended on interruption');
        finish();
        await second;
    }
});

test('explicit sound stop releases all receivers and start sound stays nonblocking', async t => {
    const {sound, wait, start, receiver, finish} = makeReceivers();
    const original = receiver('original');
    const clone = receiver('clone');
    const handlers = [wait(original), wait(clone)];
    sound.stopAllSounds();
    await Promise.all(handlers);
    const previous = wait(original);
    t.equal(start(clone), undefined);
    await previous;
    finish();
});
