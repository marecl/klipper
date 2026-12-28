# hx711_scale.py - Low-latency 4-point scale probe
# Klipper 0.11.0 / Python 3.8
#
# Copyright (C) 2025
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
from ...src import probe

class HX711ScaleEndstop:
    """Endstop wrapper that triggers via MCU trsync for minimal latency."""
    def __init__(self, scale):
        self.scale = scale
        self.mcu = scale.mcu
        self.oid = scale.oid
        self.trsync = None
        self.trigger_completion = None

    def get_mcu(self):
        return self.mcu

    def add_stepper(self, stepper):
        pass

    def get_steppers(self):
        return []

    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        # Setup trsync so MCU can stop steppers immediately
        self.trsync = self.mcu.lookup_trsync()  # simplified; real code uses trsync object
        # In real 0.11.0 code you allocate trsync and pass its oid
        threshold = self.scale.get_trigger_threshold()
        needed = self.scale.trigger_samples
        reason = 1  # ENDSTOP_REASON
        self.mcu.lookup_command(
            "start_hx711_probe oid=%c threshold=%i needed=%c trsync_oid=%c reason=%c"
        ).send([self.oid, threshold, needed, self.trsync.get_oid(), reason])
        return self.trigger_completion

    def home_wait(self, home_end_time):
        # Wait is handled by trsync on MCU; host just waits for completion
        return self.mcu.lookup_command("stop_hx711_probe oid=%c").send([self.oid])

    def query_endstop(self, print_time):
        return 0

    def multi_probe_begin(self):
        pass

    def multi_probe_end(self):
        self.mcu.lookup_command("stop_hx711_probe oid=%c").send([self.oid])


class HX711Scale:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.config = config

        dout = [p.strip() for p in config.get('dout_pins').split(',')]
        sclk = [p.strip() for p in config.get('sclk_pins').split(',')]
        self.channels = len(dout)
        if len(sclk) != self.channels:
            raise config.error("dout_pins / sclk_pins count mismatch")

        # IIR alpha as fixed-point 0-256
        alpha = config.getfloat('iir_alpha', 0.25, minval=0.01, maxval=1.0)
        self.iir_alpha_fp = int(alpha * 256)

        self.trigger_force_g = config.getfloat('trigger_force', 80.)
        self.trigger_samples = config.getint('trigger_samples', 1, minval=1, maxval=8)

        self.counts_per_gram = [None] * self.channels
        self.total_counts_per_gram = None
        self.global_correction = 1.0   # optional fine-tune from center check

        ppins = self.printer.lookup_object('pins')
        pin_params = ppins.lookup_pin(dout[0])
        self.mcu = pin_params['chip']
        self.oid = self.mcu.create_oid()
        self.mcu.register_config_callback(self._build_config)

        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('TARE_SCALE', self.cmd_TARE_SCALE)
        self.gcode.register_command('CALIBRATE_SCALE', self.cmd_CALIBRATE_SCALE)
        self.gcode.register_command('QUERY_SCALE', self.cmd_QUERY_SCALE)
        self.gcode.register_command('SET_SCALE_TRIGGER', self.cmd_SET_SCALE_TRIGGER)

        # Register as probe
        self.endstop = HX711ScaleEndstop(self)
        self.printer.lookup_object('pins').register_chip('probe', self)

    def _build_config(self):
        self.mcu.add_config_cmd(
            "config_hx711_scale oid=%d count=%d" % (self.oid, self.channels))
        dout = [p.strip() for p in self.config.get('dout_pins').split(',')]
        sclk = [p.strip() for p in self.config.get('sclk_pins').split(',')]
        for i in range(self.channels):
            d = self.mcu.lookup_pin(dout[i])
            s = self.mcu.lookup_pin(sclk[i])
            self.mcu.add_config_cmd(
                "add_hx711_chan oid=%d index=%d dout_pin=%s sclk_pin=%s iir_alpha=%d"
                % (self.oid, i, d, s, self.iir_alpha_fp))

    def get_trigger_threshold(self):
        """Convert grams to filtered counts using current calibration.
        Uses average sensitivity if individual factors exist, otherwise total.
        """
        if self.total_counts_per_gram:
            return int(self.trigger_force_g * self.total_counts_per_gram)
        # Fallback: average of individual factors
        valid = [c for c in self.counts_per_gram if c]
        if valid:
            avg = sum(valid) / len(valid)
            return int(self.trigger_force_g * avg * self.channels)
        return 500  # safe default

    def _forces_from_raw(self, raws):
        """Convert per-channel filtered counts to forces (grams)."""
        forces = []
        for i, raw in enumerate(raws):
            cpg = self.counts_per_gram[i]
            if cpg and cpg > 0:
                forces.append(raw / cpg)
            else:
                forces.append(0.0)
        return forces

    def cmd_CALIBRATE_SCALE(self, gcmd):
        mass = gcmd.get_float('MASS', above=0.)
        sensor = gcmd.get('SENSOR', 'CENTER').upper()
        raws = self._query()

        if sensor == 'CENTER':
            # Center calibration: compute total from individual factors if available,
            # otherwise fall back to raw sum.
            forces = self._forces_from_raw(raws)
            total_force = sum(forces)
            if abs(total_force) < 5:
                # No individual factors yet — use raw sum
                total_raw = sum(raws)
                if abs(total_raw) < 10:
                    raise gcmd.error("No significant change detected")
                self.total_counts_per_gram = total_raw / mass
                gcmd.respond_info("Center (raw sum): %.2f counts/g" %
                                  self.total_counts_per_gram)
            else:
                # Individual factors exist — verify / adjust global scale
                measured = total_force
                if abs(measured) < 5:
                    raise gcmd.error("No significant force detected")
                # Optional small correction factor
                correction = mass / measured
                gcmd.respond_info("Center check: measured %.1f g (correction %.3f)" %
                                  (measured, correction))
                # You can apply correction to all factors here if desired
        else:
            idx = int(sensor)
            if idx < 0 or idx >= self.channels:
                raise gcmd.error("Invalid sensor index")
            if abs(raws[idx]) < 10:
                raise gcmd.error("No change on sensor %d" % idx)
            self.counts_per_gram[idx] = raws[idx] / mass
            gcmd.respond_info("CH%d: %.2f counts/g" % (idx, self.counts_per_gram[idx]))

    def cmd_QUERY_SCALE(self, gcmd):
        raws = self._query()
        forces = self._forces_from_raw(raws)
        total = sum(forces)

        if any(self.counts_per_gram):
            gcmd.respond_info("Total force: %.1f g" % total)
            for i, f in enumerate(forces):
                gcmd.respond_info("  CH%d: %.1f g" % (i, f))
        elif self.total_counts_per_gram:
            total_raw = sum(raws)
            gcmd.respond_info("Total: %.1f g (raw sum)" %
                              (total_raw / self.total_counts_per_gram))
        else:
            gcmd.respond_info("Raw filtered: %s" % raws)

    def setup_pin(self, pin_type, pin_params):
        if pin_type != 'endstop' or pin_params['pin'] != 'z_virtual_endstop':
            raise self.printer.config_error("only z_virtual_endstop supported")
        return self.endstop

    def cmd_TARE_SCALE(self, gcmd):
        n = gcmd.get_int('SAMPLES', 16, minval=4, maxval=64)
        self.mcu.lookup_command("tare_hx711_scale oid=%c samples=%c").send(
            [self.oid, n])
        gcmd.respond_info("Scale tared (%d samples)" % n)

    def cmd_CALIBRATE_SCALE(self, gcmd):
        mass = gcmd.get_float('MASS', above=0.)
        sensor = gcmd.get('SENSOR', 'CENTER').upper()
        # In real code: average several queries here
        raws = self._query()
        if sensor == 'CENTER':
            total = sum(raws)
            if abs(total) < 10:
                raise gcmd.error("No significant change detected")
            self.total_counts_per_gram = total / mass
            gcmd.respond_info("Center: %.2f counts/g" % self.total_counts_per_gram)
        else:
            idx = int(sensor)
            if abs(raws[idx]) < 10:
                raise gcmd.error("No change on sensor %d" % idx)
            self.counts_per_gram[idx] = raws[idx] / mass
            gcmd.respond_info("CH%d: %.2f counts/g" % (idx, self.counts_per_gram[idx]))

    def cmd_QUERY_SCALE(self, gcmd):
        raws = self._query()
        if self.total_counts_per_gram:
            gcmd.respond_info("Total: %.1f g" % (sum(raws) / self.total_counts_per_gram))
        else:
            gcmd.respond_info("Raw: %s" % raws)

    def cmd_SET_SCALE_TRIGGER(self, gcmd):
        self.trigger_force_g = gcmd.get_float('FORCE', self.trigger_force_g, minval=10.)
        self.trigger_samples = gcmd.get_int('SAMPLES', self.trigger_samples, minval=1, maxval=8)
        gcmd.respond_info("Trigger: %.0fg / %d samples" % (
            self.trigger_force_g, self.trigger_samples))

    def _query(self):
        # Placeholder - real implementation uses lookup_query_command + response
        return [0, 0, 0, 0]


def load_config(config):
    return HX711Scale(config)
