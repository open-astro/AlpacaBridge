cmake_minimum_required(VERSION 3.20)

# Tests use Catch2 macros/includes; require Catch2 (v2 or v3).
find_package(Catch2 QUIET)
if(NOT Catch2_FOUND)
    message(WARNING "Catch2 not found. Install Catch2 (v2 or v3) to build AlpacaCore tests.")
    return()
endif()

set(CATCH2_MAIN_TARGET "")
if(TARGET Catch2::Catch2WithMain)
    set(CATCH2_MAIN_TARGET Catch2::Catch2WithMain)
elseif(TARGET Catch2::Catch2Main)
    set(CATCH2_MAIN_TARGET Catch2::Catch2Main)
endif()

if(CATCH2_MAIN_TARGET STREQUAL "")
    message(WARNING "Catch2 found, but no main target was exported. Skipping AlpacaCore tests.")
    return()
endif()

# Test sources
set(TEST_SOURCES
    test_alpaca_defs.cpp
    test_contract_sweep.cpp
    test_driver_rig.cpp
    test_async_connectable.cpp
    test_device_catalog.cpp
    test_attached_devices.cpp
    test_catalog_builtins.cpp
    test_device_registry.cpp
    test_device_state.cpp
    test_alpacadriver_defaults.cpp
    test_error_handling.cpp
    test_fake_pty_write.cpp
    test_host_clock.cpp
    test_host_clock_write_gate.cpp
    test_frame_layout.cpp
    test_image_validation.cpp
    test_motion_limits.cpp
    test_poll_settle.cpp
    test_atomic_file.cpp
    test_device_location_store.cpp
    test_power_port_state_store.cpp
    test_power_port_switch_driver.cpp
    test_soft_pwm_ports.cpp
    test_rotator_sync_offset_store.cpp
    test_unique_id.cpp
    test_device_name.cpp
    test_device_description.cpp
    test_polled_state.cpp
    test_fifo_mutex.cpp
    test_link_epoch.cpp
    test_single_link.cpp
    # The bounded outbound TCP connect the mount wrappers share (#2711).
    test_tcp_connect.cpp
    # The TCP endpoint claim the ZWO and Rainbow Astro mount wrappers share.
    test_network_endpoint_claim.cpp
    test_stream_link_health.cpp
    # SDK-free ZWO open bookkeeping (issue #1500): runs on every host.
    test_zwo_shared_open_table.cpp
    test_state_snapshot.cpp
    test_task_clock.cpp
    test_clock_stepper.cpp
    test_ttl_status_cache.cpp
    test_stale_fault_loss.cpp
    test_filterwheel_slots.cpp
    test_utc_offset.cpp
    test_hold_window.cpp
    test_slew_settle.cpp
    test_shared_link_registry.cpp
    test_observation_age.cpp
    test_rate_offset_model.cpp
    test_pointing_math.cpp
    test_fake_mount_motion_model.cpp
    test_fake_mount_server.cpp
    test_fake_timed_completion.cpp
    test_telescope_command_gate.cpp
    test_camera_frame_request.cpp
    test_sexagesimal.cpp
    test_thermal_camera_choice.cpp
    test_async_operation.cpp
    test_test_seams.cpp
    test_motion_owner.cpp
    test_motion_guards.cpp
    test_raw_command_policy.cpp
    test_move_axis_lease.cpp
    test_move_axis_cap.cpp
    test_lock_gate.cpp
    test_capture_session.cpp
    test_connection_resolver.cpp
    test_serial_by_id_scan.cpp
    test_usb_replug.cpp
    first_use_registries.cpp
    test_serial_link.cpp
    test_serial_read.cpp
    test_serial_scan.cpp
    test_mount_read_until_hangup.cpp
    test_mount_tcp_hangup.cpp
    # A Disconnect cancels a pending mount TCP connect (#2712); vendor cases compile in with their vendor.
    test_mount_connect_cancel.cpp
    test_nexstar_frame.cpp
    test_stress_call_guard.cpp
    test_synscan_handset_probe.cpp
    test_telescope_driver_watchdog.cpp
    test_units.cpp
    test_version_format.cpp
)

if(TARGET alpacacore_zwo)
    list(APPEND TEST_SOURCES test_zwo_camera.cpp)
    list(APPEND TEST_SOURCES test_zwo_camera_identity.cpp)
    list(APPEND TEST_SOURCES test_zwo_camera_catalog.cpp)
    list(APPEND TEST_SOURCES test_zwo_fake_sdk.cpp)
    list(APPEND TEST_SOURCES test_zwo_seam_fakes.cpp)
    list(APPEND TEST_SOURCES test_zwo_camera_clock.cpp)
    list(APPEND TEST_SOURCES test_zwo_focuser.cpp)
    list(APPEND TEST_SOURCES test_zwo_filterwheel.cpp)
    list(APPEND TEST_SOURCES test_zwo_concurrency_stress.cpp)
    list(APPEND TEST_SOURCES test_zwo_rotator.cpp)
    list(APPEND TEST_SOURCES test_zwo_rotator_reverse_stall.cpp)
    list(APPEND TEST_SOURCES test_zwo_efw_caa_link.cpp)
    list(APPEND TEST_SOURCES test_zwo_switch.cpp)
    list(APPEND TEST_SOURCES test_zwo_mutation_zd.cpp)
    list(APPEND TEST_SOURCES test_zwo_mutation_zd_devices.cpp)
    list(APPEND TEST_SOURCES test_zwo_mutation_zd_switch.cpp)
    list(APPEND TEST_SOURCES test_zwo_mutation_zd_camera.cpp)
    list(APPEND TEST_SOURCES test_zwo_asiair_switch.cpp)
    list(APPEND TEST_SOURCES test_zwo_asiair_plus_switch.cpp)
    # The libgpiod and ioctl() stubs both ASIAIR test files use; they define C symbols, so one TU only (#1862).
    list(APPEND TEST_SOURCES zwo_asiair_stubs.cpp)
    list(APPEND TEST_SOURCES test_zwo_asiair_concurrency_stress.cpp)
    list(APPEND TEST_SOURCES test_zwo_telescope.cpp)
    list(APPEND TEST_SOURCES test_zwo_fake_mount.cpp)
    list(APPEND TEST_SOURCES test_zwo_mount_sequences.cpp)
    list(APPEND TEST_SOURCES test_zwo_telescope_clock.cpp)
    list(APPEND TEST_SOURCES test_zwo_telemetry_concurrency_stress.cpp)
    # Async slew failure surfaces through Slewing (issue #575).
    list(APPEND TEST_SOURCES test_zwo_async_slew_failure.cpp)
    # AM mount serial-port ownership over a pty (issue #1202).
    list(APPEND TEST_SOURCES test_zwo_mount_serial_ownership.cpp)
    # Late reply after a timed-out command (issue #1527).
    list(APPEND TEST_SOURCES test_zwo_mount_reply_sync.cpp)
    list(APPEND TEST_SOURCES test_zwo_mount_network_isolation.cpp)
    list(APPEND TEST_SOURCES test_zwo_mount_identity.cpp)
    list(APPEND TEST_SOURCES test_zwo_mount_identity_claim.cpp)
    list(APPEND TEST_SOURCES test_zwo_mount_clock_trust.cpp)
    # Mull survivors of the AM telescope driver and mount wrapper (#3274).
    list(APPEND TEST_SOURCES test_zwo_mutation_zt_wrapper.cpp)
    list(APPEND TEST_SOURCES test_zwo_mutation_zt.cpp)
endif()

if(TARGET alpacacore_qhy)
    list(APPEND TEST_SOURCES test_qhy_enumeration.cpp test_qhy_unplug_gate.cpp)
    list(APPEND TEST_SOURCES test_qhy_camera.cpp)
    list(APPEND TEST_SOURCES qhy_camera_concurrency_stress.cpp)
    list(APPEND TEST_SOURCES test_qhy_filterwheel.cpp)
    # Contract tests for the fault-injectable QHY SDK seam (issue #321), which
    # is what lets the two files above reach the connect path at all -- the
    # real SDK's libusb hotplug init crashes on a USB-less runner.
    list(APPEND TEST_SOURCES test_qhy_fake_sdk.cpp)
    # Q-Focuser: serial JSON protocol, no SDK; the pty fake gives it a real
    # connect path, so it carries its own [stress] registration.
    list(APPEND TEST_SOURCES test_qhy_focuser.cpp)
    list(APPEND TEST_SOURCES test_qhy_focuser_snapshot.cpp)
    list(APPEND TEST_SOURCES test_qhy_focuser_concurrency_stress.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_qhy_focuser_deferred_connect.cpp)
    # Standalone QHYCFW3 over its own CP2102 USB port: bare-ASCII serial
    # protocol, no SDK; the pty fake gives it a real connect path too.
    list(APPEND TEST_SOURCES test_qhy_cfw3_filterwheel.cpp)
    list(APPEND TEST_SOURCES test_qhy_cfw3_concurrency_stress.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_qhy_cfw3_filterwheel_deferred_connect.cpp)
    # Serial-port ownership of the CFW3 and Q-Focuser links (issue #1202).
    list(APPEND TEST_SOURCES test_qhy_serial_ownership.cpp)
endif()
if(TARGET alpacacore_synscan)
    list(APPEND TEST_SOURCES test_synscan_telescope.cpp)
    list(APPEND TEST_SOURCES test_synscan_clock_trust.cpp)
    # Telescope lifecycle storm over the FakeMountServer seam (audit 3.0.1
    # follow-up): async slew / pulse-guide threads racing disconnect and
    # destruction; run under the sanitizers-tsan CI job (issue #101).
    list(APPEND TEST_SOURCES test_synscan_concurrency_stress.cpp)
    list(APPEND TEST_SOURCES test_synscan_async_park.cpp)
    list(APPEND TEST_SOURCES test_synscan_mount_sequences.cpp)
    # Async slew failure surfaces through Slewing (issue #575).
    list(APPEND TEST_SOURCES test_synscan_async_slew_failure.cpp)
    # Refused operation-slot starts leave the mount stopped and the state consistent.
    list(APPEND TEST_SOURCES test_synscan_slot.cpp)
    # A new initiator replaces a goto body blocked in an exchange without waiting for it (issue #1407).
    list(APPEND TEST_SOURCES test_synscan_initiator_supersede.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_synscan_telescope_deferred_connect.cpp)
    # Precise e/z replies decode the upper 24 bits of each field (issue #785).
    list(APPEND TEST_SOURCES test_synscan_precise_position.cpp)
    list(APPEND TEST_SOURCES test_synscan_goto_landing.cpp)
    # Getters and DeviceState served from the polled snapshot (issue #1247).
    list(APPEND TEST_SOURCES test_synscan_telescope_snapshot.cpp)
    # Serial-port ownership over a pty handset (issue #1202).
    list(APPEND TEST_SOURCES test_synscan_serial_ownership.cpp)
    list(APPEND TEST_SOURCES test_synscan_motion_owner.cpp)
    list(APPEND TEST_SOURCES test_synscan_superseded_pulse_estimate.cpp)
endif()
if(TARGET alpacacore_skywatcher)
    list(APPEND TEST_SOURCES test_skywatcher_telescope.cpp
        test_skywatcher_async.cpp test_skywatcher_serial.cpp
        test_skywatcher_pointing.cpp
        test_skywatcher_link_loss.cpp test_skywatcher_snapshot.cpp
        test_skywatcher_synlink_switch.cpp)
    # Altitude floor / meridian limit: goto target check over the fake mount
    # (open-astro#436).
    list(APPEND TEST_SOURCES test_skywatcher_motion_limits.cpp)
    list(APPEND TEST_SOURCES test_skywatcher_mount_sequences.cpp)
    # Goto backlash compensation over the fake mount (open-astro#437).
    list(APPEND TEST_SOURCES test_skywatcher_backlash.cpp)
    # Telescope [stress] coverage over the loopback UDP fake (issue #271).
    list(APPEND TEST_SOURCES test_skywatcher_concurrency_stress.cpp)
    # Getters never wait behind a command on the wire; client-clock snapshot race
    # (decision 0016, issue #1530).
    list(APPEND TEST_SOURCES test_skywatcher_getter_locks.cpp)
    # Async slew failure surfaces through Slewing (issue #575).
    list(APPEND TEST_SOURCES test_skywatcher_async_slew_failure.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_skywatcher_telescope_deferred_connect.cpp)
    list(APPEND TEST_SOURCES test_skywatcher_motion_owner.cpp)
    # Interrupted gotos, Tracking and AtHome that follow the axes, a rebuilt UDP socket (open-astro#3903)
    list(APPEND TEST_SOURCES test_skywatcher_motion_state.cpp)
    # Mull survivors in the Sky-Watcher telescope (sa, sb), wrapper and catalog (sc) (#3673).
    list(APPEND TEST_SOURCES test_skywatcher_mutation_sa.cpp test_skywatcher_mutation_sb.cpp
        test_skywatcher_mutation_sc.cpp)
endif()
if(TARGET alpacacore_ioptron)
    list(APPEND TEST_SOURCES test_ioptron_telescope.cpp test_ioptron_ieaf_focuser.cpp
        test_ioptron_filterwheel.cpp)
    # Same telescope [stress] coverage as SynScan (audit 3.0.1 follow-up).
    list(APPEND TEST_SOURCES test_ioptron_concurrency_stress.cpp)
    # iFR focuser-rotator: two devices over one shared serial session.
    list(APPEND TEST_SOURCES test_ioptron_ifr_focuser.cpp test_ioptron_ifr_rotator.cpp
        test_ioptron_ifr_concurrency_stress.cpp)
    # Async slew failure surfaces through Slewing (issue #575).
    list(APPEND TEST_SOURCES test_ioptron_async_slew_failure.cpp)
    # Site writes are refused while the mount moves (issue #2765).
    list(APPEND TEST_SOURCES test_ioptron_site_writes.cpp)
    # The fake mount's ConformU mode answers from the shared motion model (#2614).
    list(APPEND TEST_SOURCES test_ioptron_fake_motion_mode.cpp)
    list(APPEND TEST_SOURCES test_ioptron_mount_sequences.cpp)
    # Clock-sync body runs on an operation slot (issue #1368).
    list(APPEND TEST_SOURCES test_ioptron_clock_sync_slot.cpp)
    # Connected takes no lock the connect holds (issue #910).
    list(APPEND TEST_SOURCES test_ioptron_getter_locks.cpp)
    # The mount's position, Alt/Az and status are served from one polled frame (issue #2491).
    list(APPEND TEST_SOURCES test_ioptron_polled_state.cpp)
    # AbortSlew fences the async dispatch thread (issue #768).
    list(APPEND TEST_SOURCES test_ioptron_abort_slew.cpp)
    # The correcting GOTO of an Alt/Az slew (issue #4016).
    list(APPEND TEST_SOURCES test_ioptron_alt_az_correction.cpp)
    # Tracking after a jog in a GOTO and after a failed blocking slew, a pulse during a stop check (issue #4017).
    list(APPEND TEST_SOURCES test_ioptron_motion_end_tracking.cpp)
    # Mull survivors of the telescope driver, lines 387-2181 (issue #3149, group T1).
    list(APPEND TEST_SOURCES test_ioptron_mutation_t1.cpp)
    # Mull survivors of the telescope driver's MoveAxis cap, clock sync and conversions (issue #3149, group T3).
    list(APPEND TEST_SOURCES test_ioptron_mutation_t3.cpp)
    # Mull survivors of the telescope driver, lines 2187-3834 (issue #3149).
    list(APPEND TEST_SOURCES test_ioptron_mutation_t2.cpp)
    # Auto-detect resolves at connect time (issue #659): mount and iEAF.
    list(APPEND TEST_SOURCES test_ioptron_telescope_deferred_connect.cpp
        test_ioptron_ieaf_focuser_deferred_connect.cpp)
    # Serial-port ownership of the mount, iEAF and iEFW links (issue #1202).
    list(APPEND TEST_SOURCES test_ioptron_serial_ownership.cpp test_ioptron_remembered_location.cpp)
    # iGuider guide camera (UVC over V4L2) and its [stress] registration, over
    # FakeIGuiderV4L2.
    list(APPEND TEST_SOURCES test_ioptron_iguider_camera.cpp test_ioptron_iguider_concurrency_stress.cpp)
    # Mutation-survivor cases for the mount protocol wrapper (#3149).
    list(APPEND TEST_SOURCES test_ioptron_mutation_w.cpp)
    # The iGuider frame handoff between the stream worker and the exposure body (#3149 group X).
    list(APPEND TEST_SOURCES test_ioptron_mutation_x.cpp)
    # iOptron Mull survivors that only flaky cases had killed (#3149 group F).
    list(APPEND TEST_SOURCES test_ioptron_mutation_f.cpp)
    # Mull survivors of the final full telescope driver run (#3149 group H).
    list(APPEND TEST_SOURCES test_ioptron_mutation_h.cpp)
    # Mull survivors of the final full run on the merged head: wrapper parsers and the iEFW connect gate (#3149 group I).
    list(APPEND TEST_SOURCES test_ioptron_mutation_i.cpp)
    # The PowerBox Switch test only builds when its driver was compiled in
    # (i.e. libgpiod >= 2.0 was available).
    if(ALPACACORE_IOPTRON_POWERBOX)
        list(APPEND TEST_SOURCES test_ioptron_switch.cpp)
        # PowerBox Switch [stress] coverage (#271); separate file for the
        # same reason as test_ioptron_switch.cpp above.
        list(APPEND TEST_SOURCES test_ioptron_switch_concurrency_stress.cpp)
    endif()
endif()
if(TARGET alpacacore_onstep)
    list(APPEND TEST_SOURCES test_onstep_telescope.cpp)
    # The OnStep TCP read slice of the whole binary (#3274): onstep_read_slice.h.
    list(APPEND TEST_SOURCES onstep_read_slice.cpp)
    list(APPEND TEST_SOURCES test_onstep_fake_motion_mode.cpp)
    list(APPEND TEST_SOURCES test_onstep_mount_sequences.cpp)
    list(APPEND TEST_SOURCES test_onstep_clock_trust.cpp)
    # Same telescope [stress] coverage as SynScan/iOptron (audit 3.0.1 follow-up).
    list(APPEND TEST_SOURCES test_onstep_concurrency_stress.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_onstep_telescope_deferred_connect.cpp)
    # Serial link loss and relink over a pty fake (decision 0009, issue #1241).
    list(APPEND TEST_SOURCES test_onstep_link_loss.cpp)
    # Serial-port ownership over a pty (issue #1202).
    list(APPEND TEST_SOURCES test_onstep_serial_ownership.cpp)
    # Getters never wait behind a command or a Park/FindHome body on the wire
    # (decision 0016, issue #1449).
    list(APPEND TEST_SOURCES test_onstep_getter_locks.cpp)
    # Getters and DeviceState served from the polled snapshot (issue #1783).
    list(APPEND TEST_SOURCES test_onstep_telescope_snapshot.cpp)
    # The snapshot cases, one file per behaviour, all on the rig in onstep_telescope_rig.h (issue #3886).
    list(APPEND TEST_SOURCES test_onstep_telescope_snapshot_failures.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_connect_reads.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_hold_window.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_pier_side.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_rates.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_rate_offsets.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_offset_model.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_sync.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_limit_stop.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_park_home_watch.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_goto_safety.cpp)
    list(APPEND TEST_SOURCES test_onstep_telescope_altaz_correction.cpp)
    # The OnStepX focuser and the controller's shared link, with its [stress] case (issue #2223).
    list(APPEND TEST_SOURCES test_onstep_focuser.cpp)
    # The OnStepX rotator on the same shared link, with its [stress] cases (issue #2221).
    list(APPEND TEST_SOURCES test_onstep_rotator.cpp)
    # The OnStepX auxiliary features as a Switch on the same link, with its [stress] cases (issue #2222).
    list(APPEND TEST_SOURCES test_onstep_switch.cpp)
endif()
if(TARGET alpacacore_rainbowastro)
    # The Rainbow Astro RST/MC mount: the wire helpers and serial port enumeration, the fake mount's own cases, and
    # the driver's required cases. In alpacacore_tests while the all-vendors binary links; if it reaches the arm64
    # call-reach limit ("relocation truncated"), the driver cases move to a binary of their own as PrimaLuceLab's did,
    # and the [stress] registration stays here.
    list(APPEND TEST_SOURCES test_rainbowastro_protocol.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_fake.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_telescope.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_motion.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_failures.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_wrapper.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_clock_trust.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_telescope_deferred_connect.cpp)
    list(APPEND TEST_SOURCES test_rainbowastro_mount_sequences.cpp)
    # The telescope [stress] registration (check_stress_registration.py rule 4: listed inside this block).
    list(APPEND TEST_SOURCES test_rainbowastro_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_http_client)
    # The util::HttpClient libcurl implementation against a loopback server, and its
    # test-only locked decorator (decision 0023, issue #1753).
    list(APPEND TEST_SOURCES test_http_client.cpp)
endif()
if(TARGET alpacacore_remotealpaca)
    # The upstream Alpaca client against the loopback fake Alpaca server, the proxied ObservingConditions,
    # SafetyMonitor, Rotator, FilterWheel, Switch, Telescope, Focuser, CoverCalibrator, Dome and Camera over the
    # scripted HTTP client and their [stress] registration (issue #1753).
    list(APPEND TEST_SOURCES test_remotealpaca_client.cpp test_remotealpaca_observingconditions.cpp
         test_remotealpaca_safetymonitor.cpp test_remotealpaca_rotator.cpp test_remotealpaca_concurrency_stress.cpp
         test_remotealpaca_filterwheel.cpp test_remotealpaca_switch.cpp test_remotealpaca_telescope.cpp
         test_remotealpaca_focuser.cpp test_remotealpaca_covercalibrator.cpp
         test_remotealpaca_dome.cpp test_remotealpaca_camera.cpp test_remotealpaca_commands_after_disconnect.cpp)
endif()
if(TARGET alpacacore_weewx)
    # ObservingConditions [stress] coverage over the scripted HTTP client, #271, #1070, #1753.
    list(APPEND TEST_SOURCES test_weewx_observingconditions.cpp test_weewx_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_openmeteo)
    # ObservingConditions over the scripted HTTP client.
    list(APPEND TEST_SOURCES test_openmeteo_observingconditions.cpp test_openmeteo_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_openweather)
    # ObservingConditions over the scripted HTTP client, issue #3195.
    list(APPEND TEST_SOURCES test_openweather_observingconditions.cpp test_openweather_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_gemini)
    list(APPEND TEST_SOURCES test_gemini_focuser.cpp test_gemini_flatpanel.cpp test_gemini_flatpanel_v2.cpp test_gemini_flatpanel_pro.cpp
         test_gemini_pdh_switch.cpp test_gemini_remembered_location.cpp)
    # switch/covercalibrator over the pty fakes + fail-fast focuser [stress], #271
    list(APPEND TEST_SOURCES test_gemini_concurrency_stress.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_gemini_focuser_deferred_connect.cpp)
    # Getters served from a util::StateSnapshot (open-astro#1229).
    list(APPEND TEST_SOURCES test_gemini_focuser_snapshot.cpp)
    # The connect-time first poll stays inside the 5 s Connecting budget (issue #2064).
    list(APPEND TEST_SOURCES test_gemini_focuser_connect_budget.cpp)
    # Serial-port ownership through util::SerialLink (issue #1202).
    list(APPEND TEST_SOURCES test_gemini_serial_ownership.cpp)
endif()
if(TARGET alpacacore_wandererastro)
    list(APPEND TEST_SOURCES test_wandererastro_covercalibrator.cpp test_wandererastro_rotator.cpp
         test_wandererastro_filterwheel.cpp test_wandererastro_box_switch.cpp)
    # The link cases the cover, wheel and box share, one template set over the stream session (#2690).
    list(APPEND TEST_SOURCES test_wandererastro_stream_link.cpp)
    # cover/wheel/box over the pty streamer fake + fail-fast rotator [stress], #271
    list(APPEND TEST_SOURCES test_wandererastro_concurrency_stress.cpp)
    include(CheckCXXSourceCompiles)
    include(CheckLinkerFlag)
    check_cxx_source_compiles([=[
        #include <chrono>
        std::chrono::steady_clock::time_point steady_now() noexcept asm("_ZNSt6chrono3_V212steady_clock3nowEv");
        int main() { return steady_now().time_since_epoch().count() < 0; }
    ]=] ALPACACORE_HAVE_LIBSTDCXX_STEADY_CLOCK)
    check_linker_flag(CXX "LINKER:--wrap=pthread_mutex_unlock" ALPACACORE_HAVE_LINKER_WRAP)
    if(ALPACACORE_HAVE_LIBSTDCXX_STEADY_CLOCK AND ALPACACORE_HAVE_LINKER_WRAP)
        list(APPEND TEST_SOURCES test_wandererastro_boundaries.cpp)
    endif()
endif()
if(TARGET alpacacore_gemini AND TARGET alpacacore_wandererastro)
    # Serial port retune across drivers, open-astro#1202.
    list(APPEND TEST_SOURCES test_serial_port_retune_repro.cpp)
endif()
if(TARGET alpacacore_alnitak)
    list(APPEND TEST_SOURCES test_alnitak_covercalibrator.cpp test_alnitak_catalog.cpp
                             test_alnitak_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_deepskydad)
    list(APPEND TEST_SOURCES test_deepskydad_covercalibrator.cpp test_deepskydad_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_pegasusastro)
    list(APPEND TEST_SOURCES test_pegasusastro_rotator.cpp test_pegasusastro_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_primalucelab)
    # ESATTO / SESTO SENSO 3 focuser and the ARCO rotator: two devices over one shared serial session. Only the
    # [stress] registration (the TSan job runs alpacacore_tests "[stress]") and the builtin-catalog case are here;
    # the driver, link and JSON cases run in alpacacore_primalucelab_tests below.
    list(APPEND TEST_SOURCES test_primalucelab_catalog.cpp test_primalucelab_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_astroasis)
    list(APPEND TEST_SOURCES test_astroasis_focuser.cpp test_astroasis_concurrency_stress.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_astroasis_focuser_deferred_connect.cpp)
    # The hidapi stubs (fake_astroasis_hid.h); they define C symbols, so one TU only (#2879). They replace
    # hidapi for the whole alpacacore_tests binary: any other code in it that calls hid_* gets the stub's bus.
    list(APPEND TEST_SOURCES astroasis_hidapi_stubs.cpp)
endif()
if(TARGET alpacacore_jackery)
    # The codec, the shared Bluetooth session (JackeryLink over FakeJackeryBle behind LockedJackeryBle), the
    # SafetyMonitor and Switch drivers, and their [stress] registrations (decision 0028). The real BlueZ adapter is
    # linked here too but no case connects a production-built driver: its own cases run in
    # alpacacore_jackery_c_api_tests below.
    list(APPEND TEST_SOURCES test_jackery_protocol.cpp test_jackery_link.cpp test_jackery_safetymonitor.cpp
         test_jackery_switch.cpp test_jackery_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_conditions)
    list(APPEND TEST_SOURCES test_conditions_safetymonitor.cpp test_conditions_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_allsky)
    list(APPEND TEST_SOURCES test_allsky_observingconditions.cpp test_allsky_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_svbony)
    list(APPEND TEST_SOURCES test_svbony_camera.cpp test_svbony_fake_sdk.cpp)
    # Camera lifecycle storm for the issue-#116 close-order/held-mutex fixes;
    # run under the sanitizers-tsan CI job (issue #101).
    list(APPEND TEST_SOURCES test_svbony_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_svbony_power)
    list(APPEND TEST_SOURCES test_svbony_sv241_protocol.cpp test_svbony_sv241_switch.cpp
         test_svbony_sv241_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_svbony_focuser)
    list(APPEND TEST_SOURCES test_svbony_sv242_focuser.cpp test_svbony_sv242_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_gphoto)
    list(APPEND TEST_SOURCES test_gphoto_camera.cpp)
    # Fault-injectable GPhotoSDK/RawDecoder seam (issue #489): connect,
    # widget-fallback, ISO, and bulb-capture paths without hardware.
    list(APPEND TEST_SOURCES test_gphoto_fake_sdk.cpp)
    # Camera lifecycle storm (issue #241); run under the sanitizers-tsan CI job.
    list(APPEND TEST_SOURCES test_gphoto_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_celestron)
    list(APPEND TEST_SOURCES test_celestron_telescope.cpp test_celestron_cgx_protocol.cpp
         test_celestron_cgx_geometry.cpp test_celestron_cgx_telescope.cpp
         test_celestron_cgx_telemetry.cpp
         test_celestron_cgx_move_axis.cpp
         test_celestron_cgx_link_loss.cpp
         test_celestron_cgx_tcp_transport.cpp
         test_celestron_cgx_fake_motion_mode.cpp
         test_celestron_cgx_tcp_driver.cpp
         test_celestron_cgx_goto_direction.cpp
         test_celestron_cgx_goto_safety.cpp
         test_celestron_cgx_home_reference.cpp
         test_celestron_cgx_getter_wait.cpp
         test_celestron_cgx_concurrency_stress.cpp)
    list(APPEND TEST_SOURCES test_celestron_clock_trust.cpp)
    # Same telescope [stress] coverage as SynScan (audit 3.0.1 follow-up).
    list(APPEND TEST_SOURCES test_celestron_concurrency_stress.cpp)
    list(APPEND TEST_SOURCES test_celestron_async_park.cpp)
    list(APPEND TEST_SOURCES test_celestron_mount_sequences.cpp)
    # Auto-detect resolves at connect time (issue #659).
    list(APPEND TEST_SOURCES test_celestron_telescope_deferred_connect.cpp)
    # Async slew failure surfaces through Slewing (issue #575).
    list(APPEND TEST_SOURCES test_celestron_async_slew_failure.cpp)
    # Dew heater AUX payload codec.
    list(APPEND TEST_SOURCES test_celestron_dew_heater_protocol.cpp)
    # Smart DewHeater Controller 2x Switch driver.
    list(APPEND TEST_SOURCES test_celestron_dew_heater_switch.cpp)
    list(APPEND TEST_SOURCES test_celestron_dew_heater_concurrency_stress.cpp)
    # Focus motor on its own USB port (issue #896).
    list(APPEND TEST_SOURCES test_celestron_focuser.cpp test_celestron_focuser_concurrency_stress.cpp)
    # Serial-port ownership over a pty handset (issue #1202).
    list(APPEND TEST_SOURCES test_celestron_serial_ownership.cpp)
    # SkyPortal WiFi adapter beacon, for the CGX form's Find adapter button.
    list(APPEND TEST_SOURCES test_celestron_aux_beacon.cpp)
    list(APPEND TEST_SOURCES test_celestron_nexstar_motion_owner.cpp)
    list(APPEND TEST_SOURCES test_celestron_cgx_motion_owner.cpp)
    list(APPEND TEST_SOURCES test_celestron_mutation_ca.cpp
         test_celestron_mutation_cb.cpp
         test_celestron_mutation_cc_cgx.cpp
         test_celestron_mutation_cc_nexstar.cpp
         test_celestron_mutation_cd.cpp
         test_celestron_mutation_cd_dewheater.cpp
         test_celestron_mutation_cd_focuser.cpp)
endif()
if(TARGET alpacacore_bisque)
    list(APPEND TEST_SOURCES test_bisque_telescope.cpp)
    list(APPEND TEST_SOURCES test_bisque_telescope_snapshot.cpp)
    # FakeBisqueMount's ConformU mode on the shared motion model (#2697).
    list(APPEND TEST_SOURCES test_bisque_fake_motion_mode.cpp)
    list(APPEND TEST_SOURCES test_bisque_mount_sequences.cpp)
    # Connected takes no lock the connect holds (issue #910).
    list(APPEND TEST_SOURCES test_bisque_getter_locks.cpp)
    # In the [stress] pool for the connect/disconnect lifecycle (PR #115
    # round-2 ABBA regression coverage), not for a locking getter.
    list(APPEND TEST_SOURCES test_bisque_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_touptek)
    list(APPEND TEST_SOURCES test_touptek_camera.cpp)
    list(APPEND TEST_SOURCES test_touptek_camera_identity.cpp)
    list(APPEND TEST_SOURCES test_touptek_focuser.cpp)
    list(APPEND TEST_SOURCES test_touptek_filterwheel.cpp)
    # The thermal switch (camera dew heater + fan) uses the camera SDK only, so
    # it always builds with the ToupTek target.
    list(APPEND TEST_SOURCES test_touptek_thermal_switch.cpp)
    list(APPEND TEST_SOURCES test_touptek_fake_sdk.cpp)
    # The shared ToupcamFamilySDK<Api> wrapper (ToupTek and Altair) over a fake
    # Api traits struct, below the seam the other tests fake (issue #2088).
    list(APPEND TEST_SOURCES test_toupcam_family_sdk.cpp)
    # Concurrency stress over the fake SDK seam (issue #101); run under the
    # sanitizers-tsan CI job to turn latent data races into hard failures.
    list(APPEND TEST_SOURCES test_touptek_concurrency_stress.cpp)
    # The StellaVita Switch test only builds when its driver was compiled in
    # (i.e. libgpiod >= 2.0 was available).
    if(ALPACACORE_TOUPTEK_STELLAVITA)
        list(APPEND TEST_SOURCES test_touptek_switch.cpp)
        list(APPEND TEST_SOURCES test_touptek_stellavita_gpio.cpp)
    endif()
endif()
if(TARGET alpacacore_altair)
    # Runs over the ToupTek fake SDK (fake_touptek_sdk.h): the Altair camera is
    # the ToupTek camera driver behind the same seam.
    list(APPEND TEST_SOURCES test_altair_camera.cpp)
    list(APPEND TEST_SOURCES altair_concurrency_stress.cpp)
endif()
if(TARGET alpacacore_playerone)
    list(APPEND TEST_SOURCES test_playerone_camera.cpp test_playerone_identity.cpp)
    list(APPEND TEST_SOURCES test_playerone_filterwheel.cpp)
    list(APPEND TEST_SOURCES test_playerone_switch.cpp)
    list(APPEND TEST_SOURCES test_playerone_concurrency_stress.cpp)
endif()

# One move-model case set run over the ZWO EFW and the QHY CFW3 drivers (testing instructions).
if(TARGET alpacacore_zwo AND TARGET alpacacore_qhy)
    list(APPEND TEST_SOURCES test_filterwheel_move_model.cpp)
endif()

# Create test executable
add_executable(alpacacore_tests ${TEST_SOURCES})
target_link_libraries(alpacacore_tests PRIVATE alpacacore alpacacore_builtins ${CATCH2_MAIN_TARGET})
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    # Drop the sections nothing calls, so the coverage build stays inside the arm64 branch range (AlpacaCore/CMakeLists.txt).
    target_link_options(alpacacore_tests PRIVATE -Wl,--gc-sections)
endif()
if(TARGET alpacacore_zwo)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_zwo)
    # The registry in contract_sweep.h is guarded by this macro; the vendor
    # targets do not export it, so define it here or the sweep compiles empty.
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ZWO)
endif()
if(TARGET alpacacore_qhy)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_qhy)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_QHY)
    # These wrappers apply to the whole test binary. test_qhy_camera.cpp wraps pthread_mutex_lock
    # and test_qhy_focuser.cpp wraps poll. Both forward to the real call unless a watch is armed.
    target_link_options(alpacacore_tests PRIVATE "LINKER:--wrap=pthread_mutex_lock,--wrap=poll")
endif()
if(TARGET alpacacore_synscan)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_synscan)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_SYNSCAN)
endif()
if(TARGET alpacacore_skywatcher)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_skywatcher)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_SKYWATCHER)
endif()
if(TARGET alpacacore_ioptron)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_ioptron)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_IOPTRON)
    # The iGuider test pauses image conversion between on_frame's request check and its re-check.
    target_link_options(alpacacore_tests PRIVATE "LINKER:--wrap=_Znwm")
    # The iFR test pauses an old session's loss check before it can stamp the replacement session.
    target_link_options(alpacacore_tests PRIVATE "LINKER:--wrap=_ZNK10alpacacore6vendor7ioptron7IfrLink10link_aliveEv")
    # The AbortSlew test pauses the caller just after it releases its operation lock.
    target_link_options(alpacacore_tests PRIVATE "LINKER:--wrap=_ZN10alpacacore4util9StateLockD1Ev")
    # It also holds a FindHome counted as a waiting initiator just before it takes the operation lock (#3149).
    target_link_options(alpacacore_tests PRIVATE "LINKER:--wrap=_ZN10alpacacore4util9StateLockC1ERKNS0_8LockGateENS1_4ModeE")
endif()
if(TARGET alpacacore_onstep)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_onstep)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ONSTEP)
endif()
if(TARGET alpacacore_rainbowastro)
    # The guard is not inherited from the vendor target: without it contract_sweep.h compiles no Rainbow Astro entry.
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_rainbowastro)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_RAINBOWASTRO)
endif()
if(TARGET alpacacore_http_client)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_http_client)
endif()
if(TARGET alpacacore_remotealpaca)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_remotealpaca)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_REMOTEALPACA)
endif()
if(TARGET alpacacore_weewx)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_weewx)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_WEEWX)
endif()
if(TARGET alpacacore_openmeteo)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_openmeteo)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_OPENMETEO)
endif()
if(TARGET alpacacore_openweather)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_openweather)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_OPENWEATHER)
endif()
if(TARGET alpacacore_gemini)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_gemini)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_GEMINI)
    include(CheckCXXSymbolExists)
    check_cxx_symbol_exists(pthread_cond_clockwait "pthread.h" ALPACACORE_HAVE_PTHREAD_COND_CLOCKWAIT)
    if(ALPACACORE_HAVE_PTHREAD_COND_CLOCKWAIT)
        set_property(SOURCE test_gemini_pdh_switch.cpp APPEND PROPERTY COMPILE_DEFINITIONS ALPACACORE_TEST_PDH_TIMED_WAIT)
        target_link_options(alpacacore_tests PRIVATE "LINKER:--wrap=pthread_cond_clockwait")
    endif()
endif()
if(TARGET alpacacore_wandererastro)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_wandererastro)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_WANDERERASTRO)
    if(ALPACACORE_HAVE_LIBSTDCXX_STEADY_CLOCK AND ALPACACORE_HAVE_LINKER_WRAP)
        target_link_options(alpacacore_tests PRIVATE
            "LINKER:--wrap=_ZNSt6chrono3_V212steady_clock3nowEv"
            "LINKER:--wrap=pthread_mutex_unlock")
    endif()
endif()
if(TARGET alpacacore_svbony)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_svbony)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_SVBONY)
endif()
if(TARGET alpacacore_svbony_power)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_svbony_power)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_SVBONY_POWER)
endif()
if(TARGET alpacacore_svbony_focuser)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_svbony_focuser)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_SVBONY_FOCUSER)
endif()
if(TARGET alpacacore_gphoto)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_gphoto)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_GPHOTO)
endif()
if(TARGET alpacacore_celestron)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_celestron)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_CELESTRON)
endif()
if(TARGET alpacacore_bisque)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_bisque)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_BISQUE)
endif()
if(TARGET alpacacore_touptek)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_touptek)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_TOUPTEK)
endif()
if(TARGET alpacacore_altair)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_altair)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ALTAIR)
endif()
if(TARGET alpacacore_playerone)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_playerone)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_PLAYERONE)
endif()
if(TARGET alpacacore_alnitak)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_alnitak)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ALNITAK)
endif()
if(TARGET alpacacore_deepskydad)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_deepskydad)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_DEEPSKYDAD)
endif()
if(TARGET alpacacore_pegasusastro)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_pegasusastro)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_PEGASUSASTRO)
endif()
if(TARGET alpacacore_primalucelab)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_primalucelab)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_PRIMALUCELAB)
endif()
if(TARGET alpacacore_astroasis)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_astroasis)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ASTROASIS)
endif()
if(TARGET alpacacore_jackery)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_jackery)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_JACKERY)
endif()
if(TARGET alpacacore_conditions)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_conditions)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_CONDITIONS)
endif()
if(TARGET alpacacore_allsky)
    target_link_libraries(alpacacore_tests PRIVATE alpacacore_allsky)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_ENABLE_ALLSKY)
    # The allsky cases encode their synthetic star fields with the vendored stb_image_write (test only).
    set_source_files_properties(test_allsky_observingconditions.cpp PROPERTIES
        INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../external/stb")
endif()

# Driver-level build flags the registry also keys on (same names the router
# uses; AlpacaHTTP/CMakeLists.txt defines them for the router the same way).
if(TARGET alpacacore_ioptron AND ALPACACORE_IOPTRON_POWERBOX)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_IOPTRON_POWERBOX)
endif()
if(TARGET alpacacore_touptek AND ALPACACORE_TOUPTEK_STELLAVITA)
    target_compile_definitions(alpacacore_tests PRIVATE ALPACACORE_TOUPTEK_STELLAVITA)
endif()

# Both QHY and ZWO SDKs define isLeapYear() at file scope.
if(UNIX AND TARGET alpacacore_qhy AND TARGET alpacacore_zwo)
    target_link_options(alpacacore_tests PRIVATE "LINKER:--allow-multiple-definition")
endif()
include(CTest)
if(TARGET alpacacore_svbony)
    add_test(NAME svbony_sdk_symbol_isolation
        COMMAND "${CMAKE_NM}" -D --defined-only "$<TARGET_FILE:alpacacore_tests>")
    set_tests_properties(svbony_sdk_symbol_isolation PROPERTIES
        FAIL_REGULAR_EXPRESSION "[ \t]libusb_")
endif()
# Include Catch2's test discovery module
include(${Catch2_DIR}/Catch.cmake)
# The [stress] cases get the ctest label `stress`, so run_all_tests.sh can run them apart from the rest (#3371).
catch_discover_tests(alpacacore_tests TEST_SPEC "~[stress]")
catch_discover_tests(alpacacore_tests TEST_SPEC "[stress]" PROPERTIES LABELS stress)

if(TARGET alpacacore_ioptron)
    add_executable(alpacacore_iguider_v4l2_tests
        test_iguider_v4l2_wrapper.cpp
        ${AlpacaCore_SOURCE_DIR}/src/vendors/ioptron/ioptron_iguider_v4l2_wrapper.cpp)
    target_link_libraries(alpacacore_iguider_v4l2_tests PRIVATE alpacacore ${CATCH2_MAIN_TARGET})
    target_link_options(alpacacore_iguider_v4l2_tests PRIVATE
        "LINKER:--wrap=open,--wrap=ioctl,--wrap=close,--wrap=mmap,--wrap=munmap,--wrap=poll")
    catch_discover_tests(alpacacore_iguider_v4l2_tests)
endif()

# The HTTP client with a resolver that never answers: its own executable, because it replaces getaddrinfo() (#3918).
if(TARGET alpacacore_http_client)
    add_executable(alpacacore_http_client_lookup_tests test_http_client_lookup.cpp)
    target_link_libraries(alpacacore_http_client_lookup_tests PRIVATE alpacacore_http_client ${CATCH2_MAIN_TARGET}
        ${CMAKE_DL_LIBS})
    # Exports getaddrinfo(), so libcurl.so binds to it.
    set_target_properties(alpacacore_http_client_lookup_tests PROPERTIES ENABLE_EXPORTS ON)
    catch_discover_tests(alpacacore_http_client_lookup_tests)
endif()

# The PrimaLuceLab driver, link and JSON cases in their own executable. The all-vendors, coverage-instrumented
# alpacacore_tests is at the +/-128 MiB reach of an arm64 direct call (R_AARCH64_CALL26): with these cases in it,
# CI's arm64 link failed with "relocation truncated to fit". They need only alpacacore and the vendor library, so
# they link nothing else; ctest runs them with the rest, and coverage reads them from the same tree.
if(TARGET alpacacore_primalucelab)
    add_executable(alpacacore_primalucelab_tests
        test_primalucelab_focuser.cpp test_primalucelab_rotator.cpp test_primalucelab_link.cpp
        test_primalucelab_json.cpp test_primalucelab_ecco.cpp test_primalucelab_alto.cpp
        test_primalucelab_giotto.cpp test_primalucelab_units.cpp first_use_registries.cpp)
    target_link_libraries(alpacacore_primalucelab_tests PRIVATE alpacacore alpacacore_primalucelab
        ${CATCH2_MAIN_TARGET})
    target_compile_definitions(alpacacore_primalucelab_tests PRIVATE ALPACACORE_ENABLE_PRIMALUCELAB)
    catch_discover_tests(alpacacore_primalucelab_tests)
endif()

# A vendor's SDK wrappers over a fake of its C library (testing instructions, #2878): the wrapper sources and SDK
# headers the vendor target publishes (ALPACACORE_SDK_WRAPPER_SOURCES, ALPACACORE_SDK_INCLUDE_DIRS), compiled again
# with the fake and its cases into <vendor target>_c_api_tests. No vendor library is linked, so the fake's C symbols
# never meet the real ones, and ctest runs the cases with the rest.
function(alpacacore_add_fake_c_api_tests vendor_target)
    get_target_property(wrappers ${vendor_target} ALPACACORE_SDK_WRAPPER_SOURCES)
    get_target_property(sdk_includes ${vendor_target} ALPACACORE_SDK_INCLUDE_DIRS)
    if(NOT wrappers OR NOT sdk_includes)
        message(FATAL_ERROR "${vendor_target} publishes no ALPACACORE_SDK_WRAPPER_SOURCES / ALPACACORE_SDK_INCLUDE_DIRS")
    endif()
    set(exe ${vendor_target}_c_api_tests)
    add_executable(${exe} ${ARGN} ${wrappers})
    target_include_directories(${exe} PRIVATE ${sdk_includes} ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(${exe} PRIVATE alpacacore ${CATCH2_MAIN_TARGET})
    catch_discover_tests(${exe})
endfunction()

if(TARGET alpacacore_playerone)
    alpacacore_add_fake_c_api_tests(alpacacore_playerone
        fake_playerone_camera_c_api.cpp test_playerone_camera_c_api_wrapper.cpp
        fake_playerone_pw_c_api.cpp test_playerone_pw_c_api_wrapper.cpp
        ${AlpacaCore_SOURCE_DIR}/src/vendors/playerone/playerone_camera_listing.cpp)
endif()

if(TARGET alpacacore_svbony)
    alpacacore_add_fake_c_api_tests(alpacacore_svbony fake_svbony_c_api.cpp test_svbony_c_api_wrappers.cpp)
endif()
if(TARGET alpacacore_qhy)
    alpacacore_add_fake_c_api_tests(alpacacore_qhy fake_qhy_c_api.cpp test_qhy_c_api_wrappers.cpp)
endif()

if(TARGET alpacacore_zwo)
    alpacacore_add_fake_c_api_tests(alpacacore_zwo fake_zwo_c_api.cpp test_zwo_c_api_wrappers.cpp
        ${AlpacaCore_SOURCE_DIR}/src/vendors/zwo/zwo_camera_driver.cpp
        ${AlpacaCore_SOURCE_DIR}/src/vendors/zwo/zwo_switch_driver.cpp)
endif()

if(TARGET alpacacore_touptek)
    alpacacore_add_fake_c_api_tests(alpacacore_touptek fake_toupcam_c_api.cpp test_touptek_c_api_wrappers.cpp
        ${AlpacaCore_SOURCE_DIR}/src/vendors/touptek/touptek_camera_listing.cpp)
endif()

if(TARGET alpacacore_altair)
    alpacacore_add_fake_c_api_tests(alpacacore_altair fake_altaircam_c_api.cpp test_altair_c_api_wrappers.cpp)
endif()

if(TARGET alpacacore_gphoto)
    alpacacore_add_fake_c_api_tests(alpacacore_gphoto fake_gphoto_c_api.cpp test_gphoto_c_api_wrapper.cpp)
    target_link_options(alpacacore_gphoto_c_api_tests PRIVATE "LINKER:--wrap=nanosleep,--wrap=_Znwm")
endif()

# The BlueZ adapter over a single-threaded, never-blocking fake libsystemd (decision 0028 rule 12): this executable
# links neither libsystemd nor alpacacore_jackery, so a sd_bus_* symbol the fake lacks is a link error and no case
# can reach the host's system bus.
if(TARGET alpacacore_jackery)
    alpacacore_add_fake_c_api_tests(alpacacore_jackery fake_jackery_bluez_bus.cpp test_jackery_bluez_link.cpp)
endif()
