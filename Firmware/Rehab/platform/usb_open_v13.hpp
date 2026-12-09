// Finite USB and TCP open-loop group jobs. The safety task schedules native
// LOCKIN_SPIN. The fast guard can disarm it independently of USB service.
constexpr uint32_t usb_open_prepare_ms=2000, usb_open_watchdog_ms=200;
constexpr uint32_t usb_open_min_lead_ms=30, usb_open_max_lead_ms=250;
constexpr uint32_t usb_open_first_heartbeat_lead_ms=20;
constexpr uint32_t usb_open_late_ms=10;

bool usb_open_pending() {
    return usb_open.phase==UsbOpenPhase::Prepared || usb_open.phase==UsbOpenPhase::Scheduled ||
        usb_open.phase==UsbOpenPhase::Active;
}

bool usb_open_eligible() {
    return !usb_open_owned() && !bench_owned() && !stewart_owned() && !owner_session &&
        !native_writers && quiescent_axis() && bench_motor_ready() &&
        std::isfinite(motors[0].config_.current_lim) && motors[0].config_.current_lim>0;
}

uint32_t usb_open_effective_watchdog_ms() {
    return usb_open.continuous ? cont_watchdog_ms : usb_open_watchdog_ms;
}

bool usb_open_motion_allowed(uint32_t now) {
    return usb_open.phase==UsbOpenPhase::Active && (usb_open.continuous || usb_open.config.finish_distance!=0) &&
        hardware_ready() && bench_voltage_ok() &&
        uint32_t(now-usb_open.heartbeat_ms)<usb_open_effective_watchdog_ms() &&
        uint32_t(now-usb_open.dispatched_ms)<usb_open.duration_ms;
}

void usb_open_sample_locked(uint32_t now) {
    if(usb_open.phase!=UsbOpenPhase::Active)return;
    if(!usb_open.seen_armed && motors[0].is_armed_ && axes[0].current_state_==Axis::AXIS_STATE_LOCKIN_SPIN) {
        usb_open.seen_armed=true;
        usb_open.started_ms=now;
        if(usb_open.continuous && cont_last_phase_valid && std::isfinite(cont_last_phase)) {
            axes[0].open_loop_controller_.phase_=cont_last_phase;
        }
    }
    if(usb_open.seen_armed) {
        const auto value=axes[0].open_loop_controller_.total_distance_.any();
        if(value && std::isfinite(*value))usb_open.travelled=*value;
        if(usb_open.continuous) {
            const auto phase=axes[0].open_loop_controller_.phase_.any();
            if(phase && std::isfinite(*phase)) {
                cont_last_phase=*phase;
                cont_last_phase_valid=true;
            }
        }
    }
}

void usb_open_mark_fault_locked() {
    if(!usb_open_pending())return;
    usb_open_sample_locked(HAL_GetTick());
    if(usb_open.continuous && usb_open.stream.stop_reason==ContStopReason::None)
        usb_open.stream.stop_reason=ContStopReason::Fault;
    usb_open.phase=UsbOpenPhase::Fault;
    usb_open.outcome=BenchEnd::Fault;
}

void usb_open_finish_locked(BenchEnd outcome,uint32_t fault=0) {
    if(!usb_open_pending())return;
    usb_open_sample_locked(HAL_GetTick());
    usb_open.outcome=outcome;
    usb_open.phase=outcome==BenchEnd::Complete?UsbOpenPhase::Complete:
        outcome==BenchEnd::Stopped?UsbOpenPhase::Stopped:UsbOpenPhase::Fault;
    if(fault) {
        trip(fault);
    } else if(outcome!=BenchEnd::Complete || !quiescent_axis()) {
        ++fault_generation;
        command_boundary();
        if(!quiescent_axis()) {
            axes[0].requested_state_=Axis::AXIS_STATE_IDLE;
            motors[0].disarm();
        }
    }
}

void usb_open_check_expiry_locked(uint32_t now) {
    if(!usb_open_pending())return;
    if(usb_open.phase==UsbOpenPhase::Prepared) {
        if(uint32_t(now-usb_open.prepared_ms)>=usb_open_prepare_ms)
            usb_open_finish_locked(BenchEnd::Deadline);
        return;
    }
    if(uint32_t(now-usb_open.heartbeat_ms)>=usb_open_effective_watchdog_ms() ||
       (usb_open.phase==UsbOpenPhase::Active &&
        (uint32_t(axes[0].error_)&uint32_t(Axis::ERROR_WATCHDOG_TIMER_EXPIRED)))) {
        if(usb_open.continuous)usb_open.stream.stop_reason=ContStopReason::Heartbeat;
        usb_open_finish_locked(BenchEnd::Heartbeat,FaultHeartbeat);
    } else if(usb_open.continuous && usb_open.phase==UsbOpenPhase::Active &&
              ((usb_open.stream.applied && cont_reached(now,usb_open.stream.expiry)) ||
               (!usb_open.stream.applied && uint32_t(now-usb_open.execute_ms)>usb_open_late_ms))) {
        usb_open.stream.stop_reason=ContStopReason::Heartbeat;
        usb_open_finish_locked(BenchEnd::Heartbeat,FaultHeartbeat);
    } else if(!hardware_ready() || !bench_voltage_ok()) {
        if(usb_open.continuous)usb_open.stream.stop_reason=ContStopReason::Fault;
        usb_open_finish_locked(BenchEnd::Fault,FaultPlatform);
    } else if(usb_open.phase==UsbOpenPhase::Active &&
              uint32_t(now-usb_open.dispatched_ms)>=usb_open.duration_ms) {
        if(usb_open.continuous) {
            usb_open.stream.stop_reason=ContStopReason::Duration;
            usb_open_finish_locked(BenchEnd::Complete,0);
        } else {
            usb_open_finish_locked(BenchEnd::Deadline,FaultStopTimeout);
        }
    }
}

void usb_open_guard() {
    CRITICAL_SECTION() {
        const uint32_t now=HAL_GetTick();
        if(!usb_open.seen_armed)usb_open_sample_locked(now);
        usb_open_check_expiry_locked(now);
        if(!usb_open.continuous || usb_open.phase!=UsbOpenPhase::Active)return;
        auto& stream=usb_open.stream;
        const auto applied=stream.applied;
        if(!stream.apply(now)) {
            stream.stop_reason=ContStopReason::Heartbeat;
            usb_open_finish_locked(BenchEnd::Heartbeat,FaultHeartbeat);
            return;
        }
        if(applied!=stream.applied) {
            usb_open.heartbeat_ms=now;
            axes[0].watchdog_feed();
        }
        if(!usb_open.seen_armed)return;
        auto& controller=axes[0].open_loop_controller_;
        const auto travelled=controller.total_distance_.any();
        const auto velocity=controller.phase_vel_.any();
        if(!travelled || !velocity || !std::isfinite(*travelled) || !std::isfinite(*velocity)) {
            stream.stop_reason=ContStopReason::Fault;
            usb_open_finish_locked(BenchEnd::Fault,FaultPlatform);
            return;
        }
        if(!stream.track(*travelled)) {
            stream.stop_reason=ContStopReason::PathBudget;
            usb_open_finish_locked(BenchEnd::Complete,0);
            return;
        }
        if(float(uint32_t(now-usb_open.started_ms)) >= usb_open.config.ramp_time*1000.0f)
            controller.target_vel_=cont_velocity_target(stream.target,*velocity);
    }
}

void usb_open_dispatch_locked(uint32_t now) {
    // Unsigned subtraction handles HAL tick wrap.
    const uint32_t late=now-usb_open.execute_ms;
    if(late>=0x80000000u)return;
    if(!usb_open.heartbeat_seen ||
       (usb_open.continuous && (usb_open.stream.pending.sequence!=1 ||
                               usb_open.stream.pending.at!=usb_open.execute_ms))) {
        usb_open_finish_locked(BenchEnd::Heartbeat,FaultHeartbeat);
        return;
    }
    if(late>usb_open_late_ms) {
        usb_open_finish_locked(BenchEnd::Deadline,FaultStopTimeout);
        return;
    }
    if(!quiescent_axis() || !bench_motor_ready() ||
       !std::isfinite(motors[0].config_.current_lim) || usb_open.config.current>motors[0].config_.current_lim) {
        usb_open_finish_locked(BenchEnd::Fault,FaultPlatform);
        return;
    }
    if(!usb_open.continuous && usb_open.config.finish_distance==0) {
        usb_open.started_ms=now;
        usb_open_finish_locked(BenchEnd::Complete);
        return;
    }

    auto& a=axes[0];
    usb_open.saved_lockin=a.config_.general_lockin;
    usb_open.saved_watchdog=a.config_.enable_watchdog;
    usb_open.saved_watchdog_timeout=a.config_.watchdog_timeout;
    usb_open.config.ramp_distance=usb_open.saved_lockin.ramp_distance;
    a.config_.general_lockin=usb_open.config;
    a.open_loop_controller_.initial_phase_=
        (usb_open.continuous && cont_last_phase_valid && std::isfinite(cont_last_phase)) ? cont_last_phase : 0.0f;
    a.config_.watchdog_timeout=usb_open_effective_watchdog_ms()/1000.0f;
    a.watchdog_feed();
    a.config_.enable_watchdog=true;
    usb_open.configured=true;
    usb_open.dispatched_ms=now;
    usb_open.phase=UsbOpenPhase::Active;
    a.requested_state_=Axis::AXIS_STATE_LOCKIN_SPIN;
}

void usb_open_update() {
    if(!usb_open_owned())return;
    CRITICAL_SECTION() {
        const uint32_t now=HAL_GetTick();
        usb_open_sample_locked(now);
        usb_open_check_expiry_locked(now);
        if(usb_open.phase==UsbOpenPhase::Scheduled)usb_open_dispatch_locked(now);
        if(!quiescent_axis())return;
        if(usb_open.phase==UsbOpenPhase::Active) {
            const auto distance=usb_open.config.finish_distance;
            const auto travelled=axes[0].open_loop_controller_.total_distance_.any();
            const bool reached=!usb_open.continuous && usb_open.seen_armed && travelled && std::isfinite(*travelled) &&
                (distance>0 ? *travelled>=distance : *travelled<=distance);
            usb_open_finish_locked(reached?BenchEnd::Complete:BenchEnd::Fault,reached?0u:uint32_t(FaultPlatform));
        }
        if(usb_open_pending() || !quiescent_axis())return;
        if(usb_open.configured) {
            auto& a=axes[0];
            a.config_.general_lockin=usb_open.saved_lockin;
            a.open_loop_controller_.initial_phase_=0.0f;
            a.config_.watchdog_timeout=usb_open.saved_watchdog_timeout;
            if(usb_open.saved_watchdog)a.watchdog_feed();
            a.config_.enable_watchdog=usb_open.saved_watchdog;
            usb_open.configured=false;
        }
        __atomic_store_n(&usb_open_session,0,__ATOMIC_RELEASE);
    }
}

Result usb_open_status(const wire::Frame& request,wire::Writer& reply) {
    if(request.length)return Result::InvalidConfig;
    CRITICAL_SECTION() {
        const uint32_t now=HAL_GetTick();
        usb_open_sample_locked(now);
        const uint32_t flags=(motors[0].is_armed_?1u:0u) | (usb_open_eligible()?2u:0u) |
            (quiescent_axis()?4u:0u);
        reply.word(1);reply.word(now);reply.word(usb_open.epoch);reply.word(uint32_t(usb_open.phase));
        reply.word(usb_open.started_ms);reply.word(uint32_t(axes[0].current_state_));reply.word(flags);
        reply.word(latched | (odrv.any_error()?FaultPlatform:0u));reply.word(uint32_t(usb_open.outcome));
        reply.real(usb_open.config.finish_distance);reply.real(usb_open.travelled);
    }
    return Result::Ok;
}

Result usb_open_prepare(unsigned port,const wire::Frame& request,bool continuous) {
    if(request.length!=28)return Result::InvalidConfig;
    const auto* p=request.payload;
    const uint32_t epoch=wire::u32(p),duration=wire::u32(p+24);
    Axis::LockinConfig_t config{};
    config.finish_distance=bench_real(p+4);config.vel=bench_real(p+8);config.accel=bench_real(p+12);
    config.current=bench_real(p+16);config.ramp_time=bench_real(p+20);
    config.finish_on_distance=true;config.finish_on_vel=false;config.finish_on_enc_idx=false;
    if(!epoch || !duration || duration>bench_max_duration_ms)return Result::InvalidConfig;
    const float budget=config.finish_distance, speed=config.vel;
    if(continuous) {
        const float current_ramp=config.current/config.ramp_time;
        if(!(budget>0 && budget<=cont_max_path && speed>0 && speed<=cont_max_speed &&
             config.accel>0 && config.accel<=cont_max_accel && config.current>0 &&
             config.ramp_time>=cont_min_ramp_s && config.ramp_time<=cont_max_ramp_s &&
             std::isfinite(current_ramp) && current_ramp>0 &&
             duration<=cont_max_duration_ms && config.ramp_time*1000.0f+300.0f<float(duration)))
            return Result::InvalidConfig;
        config.finish_distance=0;
        config.vel=0;
        config.finish_on_distance=false;
    } else if(config.finish_distance==0) {
        if(config.vel!=0 || config.accel!=0 || !std::isfinite(config.current) || config.current<0 ||
           !std::isfinite(config.ramp_time) || config.ramp_time<0)return Result::InvalidConfig;
    } else if(!bench_parameters_valid(config,duration))return Result::InvalidConfig;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current(port))return Result::Stale;
        if(usb_open_owned() || bench_owned() || stewart_owned() || owner_session ||
           native_writers || !quiescent_axis())return Result::Busy;
        if((port==bench_port && (active_network_slot<1 || active_network_slot>6)) ||
           !usb_open_eligible())return Result::Inhibited;
        if(config.current>motors[0].config_.current_lim)return Result::InvalidConfig;
        usb_open={};
        usb_open.phase=UsbOpenPhase::Prepared;
        usb_open.epoch=epoch;usb_open.session=request.session;usb_open.port=port;usb_open.config=config;
        usb_open.duration_ms=duration;usb_open.prepared_ms=HAL_GetTick();
        usb_open.continuous=continuous;
        if(continuous) {usb_open.stream.budget=budget;usb_open.stream.speed=speed;}
        __atomic_store_n(&usb_open_session,request.session,__ATOMIC_RELEASE);
        return Result::Ok;
    }
    return Result::Inhibited;
}

Result usb_open_command(unsigned port,const wire::Frame& request,wire::Writer& reply) {
    const auto command=static_cast<wire::Command>(request.command);
    if(command==wire::Command::OpenStatus)return usb_open_status(request,reply);
    if(command==wire::Command::OpenPrepare || command==wire::Command::OpenContinuousPrepare)
        return usb_open_prepare(port,request,command==wire::Command::OpenContinuousPrepare);
    if(command==wire::Command::OpenContinuousStatus) {
        if(request.length)return Result::InvalidConfig;
        CRITICAL_SECTION() {
            usb_open_status(request,reply);
            reply.word(cont_status_revision);reply.word(usb_open.continuous?usb_open.epoch:0);
            reply.word(usb_open.stream.accepted);reply.word(usb_open.stream.applied);
            reply.word(usb_open.stream.applied_at);reply.real(usb_open.stream.target);
            reply.real(axes[0].open_loop_controller_.phase_vel_.any().value_or(0.f));
            reply.real(usb_open.stream.path);
            reply.word(uint32_t(usb_open.stream.stop_reason));
            reply.word(cont_max_duration_ms);
            reply.real(cont_max_speed);
            reply.real(cont_max_accel);
            reply.real(cont_max_path);
            reply.real(cont_min_ramp_s);
            reply.real(cont_max_ramp_s);
        }
        return Result::Ok;
    }
    const unsigned length=command==wire::Command::OpenContinuousVelocity?20u:
        (command==wire::Command::OpenStartAt?8u:4u);
    if(request.length!=length)return Result::InvalidConfig;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current(port))return Result::Stale;
        if(!usb_open.epoch || usb_open.port!=port || usb_open.session!=request.session ||
           usb_open.epoch!=wire::u32(request.payload))return Result::NotOwner;
        const uint32_t now=HAL_GetTick();
        usb_open_check_expiry_locked(now);
        if(command==wire::Command::OpenStop) {
            if(usb_open.continuous && usb_open_pending())usb_open.stream.stop_reason=ContStopReason::Stopped;
            usb_open_finish_locked(BenchEnd::Stopped);
            return Result::Ok;
        }
        if(command==wire::Command::OpenContinuousVelocity) {
            if(!usb_open.continuous ||
               (usb_open.phase!=UsbOpenPhase::Scheduled && usb_open.phase!=UsbOpenPhase::Active))
                return Result::InvalidState;
            const auto* p=request.payload;
            const ContinuousCommand target{wire::u32(p+4),wire::u32(p+8),wire::u32(p+12),bench_real(p+16)};
            if(usb_open.phase==UsbOpenPhase::Scheduled &&
               (target.sequence!=1 || target.at!=usb_open.execute_ms ||
                uint32_t(target.at-now)<usb_open_first_heartbeat_lead_ms))return Result::Stale;
            if(!usb_open.stream.submit(target,now))return Result::Stale;
            if(usb_open.phase==UsbOpenPhase::Scheduled)usb_open.heartbeat_seen=true;
            return Result::Ok;
        }
        if(command==wire::Command::OpenHeartbeat) {
            if(usb_open.continuous)return Result::InvalidState;
            if(!usb_open_pending())return Result::Ok;
            if(usb_open.phase!=UsbOpenPhase::Scheduled && usb_open.phase!=UsbOpenPhase::Active)
                return Result::InvalidState;
            if(usb_open.phase==UsbOpenPhase::Scheduled && !usb_open.heartbeat_seen) {
                // Leave time to cancel the group if another board misses its first heartbeat.
                const uint32_t lead=usb_open.execute_ms-now;
                if(lead<usb_open_first_heartbeat_lead_ms || lead>usb_open_max_lead_ms)
                    return Result::Stale;
            }
            usb_open.heartbeat_ms=now;usb_open.heartbeat_seen=true;
            if(usb_open.phase==UsbOpenPhase::Active)axes[0].watchdog_feed();
            return Result::Ok;
        }
        if(command==wire::Command::OpenStartAt) {
            if(usb_open.phase!=UsbOpenPhase::Prepared)return Result::InvalidState;
            const uint32_t execute=wire::u32(request.payload+4), lead=execute-now;
            if(lead<usb_open_min_lead_ms || lead>usb_open_max_lead_ms)return Result::InvalidConfig;
            usb_open.execute_ms=execute;usb_open.heartbeat_ms=now;
            usb_open.phase=UsbOpenPhase::Scheduled;
            return Result::Ok;
        }
    }
    return Result::Unsupported;
}
