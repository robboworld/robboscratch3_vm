const Cast = require('../util/cast');
const MathUtil = require('../util/math-util');
const Timer = require('../util/timer');


class Scratch3RobotBlocks {
    constructor (runtime) {
        /**
         * The runtime instantiating this block package.
         * @type {Runtime}
         */
         this.SensorsData=[];
         this.runtime = runtime;
         this.rgbPins = null;
         if (runtime && runtime.on) {
             runtime.on('PROJECT_LOADED', () => { this.rgbPins = null; });
         }
         this.timer=0;
         this.first_a=1;
         this.first_d=1;
          this.sounds=[
33,35,37,39,41,44,46,49,52,55,58,62,
65, 69, 73, 78, 82, 87, 93, 98, 104, 110, 117, 123,
131, 139, 147, 156, 165, 175, 185, 196, 208, 220, 233, 247,
262, 277, 294, 311, 330, 349, 370, 392, 415, 440, 466, 494,
523, 554, 587, 622, 659, 698, 740, 784, 831, 880, 932, 988,
1047, 1109, 1175, 1245, 1319, 1397, 1480, 1568, 1661, 1760, 1865, 1976,
2093, 2217, 2349, 2489, 2637, 2794, 2960, 3136, 3322, 3520, 3729, 3951];

            this.sound_flag=0;

            this.sound_time=Date.now();

    }

    /**
     * Retrieve the block primitives implemented by this package.
     * @return {object.<string, Function>} Mapping of opcode to Function.
     */
    getPrimitives () {
        return {
            newcat_rgb_pins: this.newcat_rgb_pins,
            newcat_rgb_color: this.newcat_rgb_color,
            newcat_set_ana:this.newcat_set_ana,
            newcat_set_dig:this.newcat_set_dig,
            newcat_read_ana:this.newcat_read_ana,
            newcat_read_dig:this.newcat_read_dig,
            newcat_servo:this.newcat_servo,
            newcat_play_sound:this.newcat_play_sound,
            newcat_go_dig:this.newcat_go_dig,
            newcat_go_anal:this.newcat_go_anal,
            newcat_go_sonic:this.newcat_go_sonic,
            newcat_go_sonic_d9:this.newcat_go_sonic,
            newcat_set_hum:this.newcat_set_hum,
            newcat_set_pult:this.newcat_set_pult,
            newcat_set_text:this.newcat_set_text,
            newcat_init_lcd:this.newcat_init_lcd,
            newcat_set_kursor:this.newcat_set_kursor,
            // Legacy SB3 only. Arduino firmware v3 has no stepper commands.
            newcat_set_shag: () => {},
            newcat_shag_init: () => {}
        };
    }

     check_value_out_of_range(value,low,high){

        return (value > high)?high:((value < low)?low:value);

    }

    check_0_and_255(value)
    {
            return (value < 0)?0:(value > 255)?255:value;

    }
    newcat_rgb_pins (args) {
        const pins = [args.RED_PIN, args.GREEN_PIN, args.BLUE_PIN].map(Number);
        const valid = pins.every(pin => [3, 5, 6, 9, 10, 11].includes(pin));
        this.rgbPins = valid && new Set(pins).size === 3 ? pins : null;
    }

    newcat_rgb_color (args) {
        if (!this.rgbPins) return;
        [args.RED, args.GREEN, args.BLUE].forEach((value, index) => {
            const level = Math.round(MathUtil.clamp(Cast.toNumber(value), 0, 255));
            this.runtime.ACA.setAnalogPin(this.rgbPins[index], level);
        });
    }

    newcat_set_ana(args,util)
    {
    this.runtime.ACA.setAnalogPin(Number(args.PWM_PINS), this.check_0_and_255(Number(args.NUM)));
    }
    newcat_set_dig(args,util)
    {
        // A reporter can replace the dropdown. Only bit 7 encodes the level.
        const level = Cast.toNumber(args.HIGH_LOW) === 0 ? 0 : 1;
        this.runtime.ACA.setDigitalPin(Number(args.PIN), level);
    }
    newcat_go_dig(args,util)
    {
    this.runtime.ACA.getDigitalPin(Number(args.PIN));
    }
    newcat_go_anal(args,util)
    {
    this.runtime.ACA.getAnalogPin(Number(args.PIN_ANAL));
    }
    newcat_read_ana(args,util)// TODO: improve this filter behavior
    {
        return(this.runtime.ACA.get_pin(args.PIN));
    }
    newcat_read_dig(args,util)// TODO: improve this filter behavior
    {
        return(this.runtime.ACA.get_pin(args.PIN));
    }
    newcat_go_sonic(args,util)
    {
        // Firmware v3 uses D9 for both sensors and indexes its sensor array by Echo.
        const echo = Cast.toNumber(args.SOSONIC);
        if (echo === 2 || echo === 3) {
            this.runtime.ACA.set_sonic(echo, 9);
        }
    }

    newcat_servo(args,util)
    {
   // this.runtime.ACA.servo(Number(args.PIN),Number(args.ANGLE));
      let angle = Math.round(Number(args.ANGLE));
      this.runtime.ACA.servo(Number(args.PIN),this.check_value_out_of_range(angle,-180,180));
    }
    newcat_play_sound(args,util)
    {

        if(this.sound_flag==0)
        {

        let note_type =  Math.round(Number(args.NOTE_TYPE));

        this.sound_time = setTimeout(()=>{this.sound_flag=2;},args.NOTE_DURA * 250);
        this.sound_flag=1;
        this.runtime.ACA.play_sound(this.sounds[this.check_value_out_of_range(note_type,0,83)],Number(args.NOTE_DURA),Number(args.PIN));
        util.yield();
        }
        else if(this.sound_flag==1)
        {
        util.yield();
        }
        else {
        this.sound_flag=0;
        }

    }
    newcat_set_hum(args,util)
    {
      this.runtime.ACA.hum(Number(args.NUM),Number(args.NUM2));
    }
    newcat_set_pult(args,util)
    {
        this.runtime.ACA.pult(Number(args.NUM));
    }
    newcat_set_text(args,util)
    {

      // console.warn(args.MESSAGE);
      // console.warn(typeof(args.MESSAGE));

      try {
        
        var msg = Cast.toString(args.MESSAGE);

        console.warn(msg);
        console.warn(typeof(msg));

      } catch (error) {

        console.error(`${error}`);
        
      }
   
      this.runtime.ACA.set_text(msg);
    }
    newcat_set_kursor(args,util)
    {
      this.runtime.ACA.curse(Number(args.NUM),Number(args.STOLB));
    }
    newcat_init_lcd(args,util)
    {
      this.runtime.ACA.init_lcd();
    }
    //*/
    }
    module.exports = Scratch3RobotBlocks;
