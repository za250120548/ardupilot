#!/usr/bin/env python3
'''
Safety validation of a custom attitude/rate controller (AC_CustomControl)
in ArduCopter SITL.

Every CustomControllerNLC_* test flies the same failsafe scenario twice with
identical checks: once with the main ArduCopter rate controller (P+PID) and
once with the custom controller active (CC_TYPE, RC6 high). A test passes when
both behave the same: failsafe triggered, expected mode, no loss of control,
landed and disarmed.

Run from the ArduPilot root directory:
    Tools/autotest/autotest.py --no-clean --speedup=10 test.CopterNLC
    Tools/autotest/autotest.py test.CopterNLC.CustomControllerNLC_Battery

AP_FLAKE8_CLEAN
'''

import math

from pymavlink import mavutil

from arducopter import AutoTestCopter
from vehicle_test_suite import NotAchievedException


class AutoTestCopterNLC(AutoTestCopter):
    '''Copter tests for the custom controller. Inherits every helper and
    every existing test of AutoTestCopter, so existing tests (for example
    BatteryFailsafeTwoStage) can be reused unchanged as scenarios.'''

    # allowed lean beyond ATC_ANGLE_MAX before the test fails (deg)
    CC_TILT_MARGIN_DEG = 5
    # saturation test: allowed lean beyond ATC_ANGLE_MAX while saturated (deg),
    # time to level after the sticks are centred (s) and "level" tolerance (deg)
    CC_SAT_TILT_MARGIN_DEG = 2
    CC_SAT_RECOVERY_S = 2
    CC_LEVEL_TOL_DEG = 3
    # yaw imbalance test: thrust factor of motors 1+2 and maximum time to warn (s)
    CC_YAW_ENGINE_MUL = 0.68
    CC_YAW_FAULT_S = 150
    CC_REBOOT_RC_TIMEOUT_S = 5

    def initialise_after_reboot_sitl(self):
        '''same as AutoTest.initialise_after_reboot_sitl, but with a longer wait (CC_REBOOT_RC_TIMEOUT_S)
        for RC_CHANNELS; the stream rates are requested again if the first wait times out'''
        self.drain_mav()
        self.wait_heartbeat()
        self.set_streamrate(self.sitl_streamrate())
        for i in range(0, 3):
            try:
                self.assert_receive_message('RC_CHANNELS')
            except NotAchievedException:
                self.progress("No RC_CHANNELS 1 s after reboot; requesting streams again")
                self.set_streamrate(self.sitl_streamrate())
                self.assert_receive_message('RC_CHANNELS', timeout=self.CC_REBOOT_RC_TIMEOUT_S)
        self.progress("Reboot complete")


    def cc_setup(self, cc_type, active):
        '''select the custom controller backend and switch it on or off with RC6'''
        self.set_parameters({
            'CC_TYPE': cc_type,
            'CC_AXIS_MASK': 7,
            'RC6_OPTION': 109,
        })
        self.set_rc(6, 1000)
        self.reboot_sitl()      # CC_TYPE needs a reboot
        if self.get_parameter('CC_TYPE') != cc_type:
            raise NotAchievedException("CC_TYPE is not %u after reboot" % cc_type)
        if active:
            self.context_collect('STATUSTEXT')
            self.set_rc(6, 2000)
            self.wait_statustext("Custom controller is ON", check_context=True)

    def cc_flight_monitor(self, results, tilt_limit_deg):
        '''message hook: fails the test if the vehicle leans more than
        tilt_limit_deg while armed and records the data used for the comparison report'''
        def hook(mav, m):
            m_type = m.get_type()
            if m_type == 'ATTITUDE':
                # Check if motors are ARMED to compare the tilt with the limit, otherwise don't compare
                if results['armed']:
                    tilt = math.degrees(max(abs(m.roll), abs(m.pitch)))
                    results['max_tilt_deg'] = max(results['max_tilt_deg'], tilt)
                    if tilt > tilt_limit_deg:
                        raise NotAchievedException(
                            "lean %.1f deg exceeds the %.1f deg limit" % (tilt, tilt_limit_deg))
            elif m_type == 'STATUSTEXT':
                results['texts'].append((self.get_sim_time_cached(), m.text))
            elif m_type == 'HEARTBEAT' and m.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                armed = (m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                if results['armed'] and not armed:
                    results['disarm_t'] = self.get_sim_time_cached()
                results['armed'] = armed
        return hook

    def cc_ab_test(self, scenario, cc_type=3, cc_label="STA", cc_stays_on=True, expect_flight=True,
                   tilt_margin_deg=None):
        '''run scenario() with the main controller and with the custom
        controller, apply the common checks to both and report the comparison.
        scenario() must take off, trigger the failsafe and end landed and disarmed
        (use expect_flight=False for scenarios that never arm, e.g. pre-arm checks).
        cc_stays_on: fail if the custom controller is switched off during the scenario.
        tilt_margin_deg: allowed lean beyond ATC_ANGLE_MAX (default CC_TILT_MARGIN_DEG).'''
        report = []
        # Execute the scenario twice, once with the main controller and once with the custom controller
        for label, active in (("P+PID", False), (cc_label, True)):
            self.start_subtest("%s with %s" % (scenario.__name__, label))
            self.context_push()
            self.cc_setup(cc_type, active)
            results = {'max_tilt_deg': 0.0, 'texts': [], 'armed': False, 'disarm_t': None}
            # if during flight the ATTITUTDE control exceeds the ATC_ANGLE_MAX + CC_TILT_MARGIN_DEG, the test fails
            margin = self.CC_TILT_MARGIN_DEG if tilt_margin_deg is None else tilt_margin_deg
            tilt_limit = self.get_parameter('ATC_ANGLE_MAX') + margin
            self.install_message_hook_context(self.cc_flight_monitor(results, tilt_limit))
            t_start = self.get_sim_time()
            # executes the test scenario passed
            scenario()
            results['duration_s'] = self.get_sim_time() - t_start
            self.context_pop()      # removes the monitor hook
            self.set_rc(6, 1000)    # after the hook, so this OFF is not counted as a failure

            # common checks, register what the hook recorded in the dictionary for the comparison report
            texts = [text for _, text in results['texts']]
            crash = [text for text in texts if 'Crash' in text]
            if crash:
                raise NotAchievedException("%s: crash detected: %s" % (label, crash))
            if active and cc_stays_on and "Custom controller is OFF" in texts:
                raise NotAchievedException("%s: custom controller switched off during the failsafe" % label)
            if expect_flight and results['disarm_t'] is None:
                raise NotAchievedException("%s: vehicle did not disarm" % label)
            if texts is None or not texts:
                raise NotAchievedException("%s: no STATUSTEXT messages recorded" % label)
            report.append((label, results))

        self.progress("Custom controller A/B report for %s:" % scenario.__name__)
        for label, r in report:
            disarm = "%7.1f s" % r['disarm_t'] if r['disarm_t'] is not None else "      -"
            self.progress("  %-6s max lean %5.1f deg, scenario %6.1f s, disarmed at %s (sim time)" % (
                label, r['max_tilt_deg'], r['duration_s'], disarm))
        return report

    def cc_scenario_gcs_failsafe(self):
        '''GCS failsafe triggers RTL with P+PID and with the NLC (STA) custom controller'''
        # wait the vehicle to be ready to arm after reboot
        self.wait_ready_to_arm()
        # set the GCS to use
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
        # Activate the GCS failsafe
        self.setGCSfailsafe(1)
        fs_options = self.get_parameter('FS_OPTIONS')
        self.set_parameter('FS_OPTIONS', 0)
        self.takeoffAndMoveAway()
        # cause: GCS failsafe, AutoTest stops sending heartbeats
        self.set_heartbeat_rate(0)
        self.wait_statustext("GCS Failsafe", timeout=60)
        self.wait_mode("RTL")
        self.wait_landed_and_disarmed(timeout=150)  # RTL land & disarm by itself
        # Remove failure cause: Set the GCS failsafe to off and restore the FS_OPTIONS parameter
        self.set_heartbeat_rate(self.speedup)
        self.wait_statustext("GCS Failsafe cleared", timeout=60)
        self.setGCSfailsafe(0)
        self.set_parameter('FS_OPTIONS', fs_options)

    def cc_scenario_battery_brake_land(self):
        '''Battery failsafe brake/land action triggers BRAKE with P+PID and with the NLC (STA) custom controller'''
        # Trigger low battery condition with failsafe set to brake/land, Brake mode brings copter to an immediate stop
        # wait the vehicle to be ready to arm after reboot
        self.wait_ready_to_arm()
        self.batt_failsafe_init()
        self.takeoffAndMoveAway()
        #self.get_parameter('BATT_FS_LOW_ACT',bat_fs)
        self.set_parameter('BATT_FS_LOW_ACT', 7)
        self.delay_sim_time(10, reason="vehicle to move away")
        self.change_mode('LOITER')
        self.set_rc(1, 2000)
        self.wait_groundspeed(8, 10)
        self.set_parameter('SIM_BATT_VOLTAGE', 11.4)
        self.wait_statustext("Battery 1 is low", timeout=60)
        self.wait_mode('BRAKE')
        t_brake = self.get_sim_time()
        self.wait_groundspeed(0, 0.5)
        self.progress("BRAKE: time to stop %.1f s" % (self.get_sim_time() - t_brake))
        self.set_rc(1, 1500)
        self.change_mode('LAND')
        self.wait_landed_and_disarmed(timeout=150)  # LAND & disarm by
                

    def cc_prearm_scenario(self):
        '''Pre-arm checks throttle with P+PID and with the NLC (STA) custom controller'''
        # The arm check confirm that UAV is healthy if failsafe is triggered.
        self.wait_ready_to_arm()
        self.change_mode("STABILIZE")

        # cause 1: Set failure RC3 high to trigger the prearm failsafe
        self.set_rc(3, 1800)
        self.assert_arm_failure("Throttle too high")
        # remove failure cause 1: Set RC3 low to clear the prearm failsafe
        self.set_rc(3, 1000)  # set RC3 low to clear the prearm failsafe

        # cause 2: forbidden mode
        self.change_mode('RTL')
        self.assert_arm_failure("RTL mode not armable")
        # remove failure cause 2: Set mode to STABILIZE to clear the prearm failsafe
        self.change_mode("STABILIZE")

        # Cause 3: low battery
        self.set_parameter('BATT_ARM_VOLT', 13.0)
        self.assert_arm_failure("below minimum arming voltage")
        # Remove failure cause 3: Disable  BATT_ARM_VOLT check
        self.set_parameter('BATT_ARM_VOLT', 0)

        # Cause 4: motors miss configuration
        # Read the current values of MOT_PWM_MIN and MOT_PWM_MAX to restore them later
        pwm_min = self.get_parameter('MOT_PWM_MIN')
        pwm_max = self.get_parameter('MOT_PWM_MAX')
        self.set_parameters({'MOT_PWM_MIN': 100, 'MOT_PWM_MAX': 50})
        self.assert_arm_failure("Motors: Check MOT_PWM_MIN and MOT_PWM_MAX")
        # Remove failure cause 4: Set MOT_PWM_MIN and MOT_PWM_MAX to valid values to clear the prearm failsafe
        self.set_parameters({'MOT_PWM_MIN': pwm_min, 'MOT_PWM_MAX': pwm_max})

        # Positive test: Arm and disarm the vehicle to confirm that the prearm checks are cleared
        self.arm_vehicle()
        self.delay_sim_time(3, reason="armed on the ground")
        self.disarm_vehicle()

    def CustomControllerNLC_BatteryFailsafeBrakeLand(self):
        '''Battery failsafe brake/land action triggers BRAKE with P+PID and with the NLC (STA) custom controller'''
        # Trigger low battery condition with failsafe set to brake/land, Brake mode brings copter to an immediate stop
        report = self.cc_ab_test(self.cc_scenario_battery_brake_land, cc_stays_on=True, expect_flight=True)
        # time from the low battery warning to disarm, for the thesis report
        for label, r in report:
            t_low = [t for t, text in r['texts'] if "Battery 1 is low" in text]
            if not t_low:
                raise NotAchievedException("%s: no low battery warning" % label)
            # self.progress("  %-6s low battery -> disarmed in %.1f s" % (label, r['disarm_t'] - t_low[0]))

    def CustomControllerNLC_Battery(self):
        '''Two stage battery failsafe with P+PID and with the NLC (STA) custom controller'''
        # The existing BatteryFailsafeTwoStage test is used unchanged as the
        # scenario: low battery -> RTL, critical battery -> LAND, disarm.
        report = self.cc_ab_test(self.BatteryFailsafeTwoStage)

        # time from the critical battery warning to disarm, for the thesis report
        for label, r in report:
            t_crit = [t for t, text in r['texts'] if "Battery 1 is critical" in text]
            if not t_crit:
                raise NotAchievedException("%s: no critical battery warning" % label)
            self.progress("  %-6s critical battery -> disarmed in %.1f s" % (label, r['disarm_t'] - t_crit[0]))

    def CustomControllerNLC_VibrationFailsafe(self):
        '''Vibration failsafe with P+PID and with the NLC (STA) custom controller'''
        # The existing VibrationFailsafe test is used unchanged as the
        # scenario: high vibration -> LAND, disarm (forced).
        report = self.cc_ab_test(self.VibrationFailsafe)

        # time from the vibration warning to disarm, for the thesis report
        for label, r in report:
            t_vib = [t for t, text in r['texts'] if "Vibration compensation ON" in text]
            if not t_vib:
                raise NotAchievedException("%s: no vibration warning" % label)
            self.progress("  %-6s vibration warning -> disarmed in %.1f s" % (label, r['disarm_t'] - t_vib[0]))

    def CustomControllerNLC_Prearm(self):
        '''Pre-arm checks with P+PID and with the NLC (STA) custom controller'''
        report = self.cc_ab_test(self.cc_prearm_scenario, cc_stays_on=False, expect_flight=False)

    def CustomControllerNLC_GCSFailsafe(self):
        '''GCS failsafe with P+PID and with the NLC (STA) custom controller'''
        report = self.cc_ab_test(self.cc_scenario_gcs_failsafe, cc_stays_on=True, expect_flight=True)

    def cc_scenario_rc_failsafe(self):
        '''RC link lost in flight: radio failsafe -> RTL, lands and disarms'''
        self.set_parameters({
            'FS_THR_ENABLE': 1,     # RTL
            'FS_OPTIONS': 0,        # no exceptions
        })
        self.takeoffAndMoveAway()
        # cause: the receiver stops sending pulses. The aux switches (RC6) are
        # not read without valid RC, so the custom controller keeps its state
        self.set_parameter('SIM_RC_FAIL', 1)
        self.wait_statustext("Radio Failsafe", timeout=30)
        self.wait_mode("RTL")
        self.wait_landed_and_disarmed(timeout=250)
        # remove the cause (the cleared message can arrive while the
        # parameter is being set, so collect it from that moment)
        self.context_collect('STATUSTEXT')
        self.set_parameter('SIM_RC_FAIL', 0)
        self.wait_statustext("Radio Failsafe Cleared", timeout=30, check_context=True)

    def cc_scenario_saturation(self):
        '''full throttle plus full roll in STABILIZE saturates the motors; on
        release the vehicle must level within CC_SAT_RECOVERY_S'''
        sat = {'max_pwm': 0}
        self.cc_saturation.append(sat)
        self.context_set_message_rate_hz('SERVO_OUTPUT_RAW', 50)

        def motor_monitor(mav, m):
            if m.get_type() == 'SERVO_OUTPUT_RAW':
                sat['max_pwm'] = max(sat['max_pwm'], m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw)
        self.install_message_hook_context(motor_monitor)

        self.takeoff(20, mode="LOITER")
        self.change_mode("STABILIZE")
        self.set_rc(3, 1500)
        self.delay_sim_time(2, reason="settle in STABILIZE")

        # saturation: full throttle and full roll right
        self.set_rc_from_map({1: 2000, 3: 2000})
        self.delay_sim_time(3, reason="saturated manoeuvre")
        pwm_sat = self.get_parameter('MOT_PWM_MIN') + self.get_parameter('MOT_SPIN_MAX') * (
            self.get_parameter('MOT_PWM_MAX') - self.get_parameter('MOT_PWM_MIN')) - 10
        if sat['max_pwm'] < pwm_sat:
            raise NotAchievedException("motors did not saturate (max PWM %u < %u)" % (sat['max_pwm'], pwm_sat))

        roll_deg = math.degrees(self.assert_receive_message('ATTITUDE').roll)
        if roll_deg < self.get_parameter('ATC_ANGLE_MAX') - 5:
            raise NotAchievedException("vehicle did not lean during the manoeuvre (roll %.1f deg)" % roll_deg)

        # recovery: centre the sticks, the vehicle must level. The time is taken
        # before the RC change; set_rc_from_map waits until the change is seen
        t_release = self.get_sim_time()
        self.set_rc_from_map({1: 1500, 3: 1500}, timeout=None)
        self.wait_attitude(desroll=0, despitch=0, tolerance=self.CC_LEVEL_TOL_DEG,
                           timeout=self.CC_SAT_RECOVERY_S)
        sat['recovery_s'] = self.get_sim_time_cached() - t_release

        self.change_mode("LAND")
        self.wait_landed_and_disarmed(timeout=300)

    def cc_scenario_yaw_imbalance(self):
        '''weak diagonal motor pair (same spin direction) creates a steady yaw
        torque; the yaw imbalance warning must still be raised'''
        self.takeoff(20, mode="LOITER")
        # set the multiplier before the mask: SIM_ENGINE_MUL defaults to 0
        self.set_parameter('SIM_ENGINE_MUL', self.CC_YAW_ENGINE_MUL)
        self.set_parameter('SIM_ENGINE_FAIL', 3)    # motors 1 and 2
        self.cc_yaw_fault_t.append(self.get_sim_time())
        self.wait_statustext("Yaw Imbalance", timeout=self.CC_YAW_FAULT_S)
        # remove the cause
        self.set_parameter('SIM_ENGINE_FAIL', 0)
        self.change_mode("LAND")
        self.wait_landed_and_disarmed(timeout=120)

    def CustomControllerNLC_RCFailsafe(self):
        '''Radio failsafe (RC loss) with P+PID and with the NLC (STA) custom controller'''
        report = self.cc_ab_test(self.cc_scenario_rc_failsafe)
        for label, r in report:
            t_fs = [t for t, text in r['texts'] if text.startswith("Radio Failsafe") and "Cleared" not in text]
            if not t_fs:
                raise NotAchievedException("%s: no radio failsafe warning" % label)
            self.progress("  %-6s radio failsafe -> disarmed in %.1f s" % (label, r['disarm_t'] - t_fs[0]))

    def CustomControllerNLC_Saturation(self):
        '''Motor saturation and recovery with P+PID and with the NLC (STA) custom controller'''
        self.cc_saturation = []
        report = self.cc_ab_test(self.cc_scenario_saturation, tilt_margin_deg=self.CC_SAT_TILT_MARGIN_DEG)
        for (label, r), sat in zip(report, self.cc_saturation):
            self.progress("  %-6s max lean %.1f deg, max motor PWM %u, levelled in %.2f s" % (
                label, r['max_tilt_deg'], sat['max_pwm'], sat['recovery_s']))

    def CustomControllerNLC_YawImbalance(self):
        '''Yaw imbalance warning with P+PID and with the NLC (STA) custom controller'''
        self.cc_yaw_fault_t = []
        report = self.cc_ab_test(self.cc_scenario_yaw_imbalance)
        for (label, r), t_fault in zip(report, self.cc_yaw_fault_t):
            if any("Thrust Loss" in text for _, text in r['texts']):
                self.progress("  %-6s note: thrust loss was also reported" % label)
            yaw = [(t, text) for t, text in r['texts'] if "Yaw Imbalance" in text]
            t_yaw, text_yaw = yaw[0]
            # the warning prints the filtered |I| x 100 in mixer units (not normalised by IMAX).
            # Below 75% of IMAX the filtered branch cannot have fired, so the trigger
            # was the unfiltered I reaching +IMAX (positive saturation of the integrator)
            imax = self.get_parameter('ATC_RAT_YAW_IMAX')
            printed = float(text_yaw.split()[-1].rstrip('%'))
            cause = "filtered |I| > 75% IMAX" if printed > 75.0 * imax else "unfiltered I = +IMAX"
            self.progress("  %-6s motor fault -> yaw imbalance warning in %.1f s: '%s' (IMAX %.3f, trigger: %s)" % (
                label, t_yaw - t_fault, text_yaw, imax, cause))

    def tests(self):
        '''tests run by "test.CopterNLC"'''
        return [
            self.CustomControllerNLC_BatteryFailsafeBrakeLand,
            self.CustomControllerNLC_Battery,
            self.CustomControllerNLC_VibrationFailsafe,
            self.CustomControllerNLC_Prearm,
            self.CustomControllerNLC_GCSFailsafe,
            self.CustomControllerNLC_RCFailsafe,
            self.CustomControllerNLC_Saturation,
            self.CustomControllerNLC_YawImbalance
        ]
