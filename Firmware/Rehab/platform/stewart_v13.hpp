// V1.3 USB CDC or TCP group session. Admission is in the safety task; the native control
// callback consumes one scheduled target under the shared IRQ exclusion.
constexpr uint32_t stewart_watchdog_ms=200, stewart_prepare_ms=2000;
constexpr uint32_t stewart_lookahead_ms=100, stewart_lateness_ms=5;
constexpr uint32_t stewart_max_interval_ms=200;

bool stewart_feedback(float& length,float& velocity) {
    auto& a=axes[0];
    if(!a.homing_.is_homed || !a.encoder_.is_ready_ || stewart.calibration.mm_per_turn==0)return false;
    const auto turns=a.encoder_.pos_estimate_.present();
    const auto speed=a.encoder_.vel_estimate_.present();
    if(!turns || !speed)return false;
    const auto& c=stewart.calibration;
    length=c.reference_mm+(*turns-c.reference_turns)*c.mm_per_turn;
    velocity=*speed*c.mm_per_turn;
    return std::isfinite(length) && std::isfinite(velocity);
}

bool stewart_limits_ok() {
    auto& a=axes[0];
    return !a.min_endstop_.get_state() && !a.max_endstop_.get_state();
}

bool stewart_permits_motion(uint32_t now) {
    return stewart.phase==StewartPhase::Enabled && hardware_ready() && bench_voltage_ok() &&
        axes[0].homing_.is_homed && axes[0].encoder_.is_ready_ && stewart_limits_ok() &&
        uint32_t(now-stewart.last_ms)<stewart_watchdog_ms;
}

void stewart_guard() {
    CRITICAL_SECTION() {
        if(stewart.phase!=StewartPhase::Enabled)return;
        if(uint32_t(HAL_GetTick()-stewart.last_ms)>=stewart_watchdog_ms ||
           (uint32_t(axes[0].error_)&uint32_t(Axis::ERROR_WATCHDOG_TIMER_EXPIRED))) {
            trip(FaultTargetExpired,false);
        } else if(!hardware_ready() || !bench_voltage_ok() || !stewart_limits_ok() ||
                  (stewart.was_armed && !motors[0].is_armed_)) {
            trip(FaultPlatform,false);
        }
    }
}

void stewart_control() {
    CRITICAL_SECTION() {
        if(stewart.phase!=StewartPhase::Enabled)return;
        const uint32_t now=HAL_GetTick();
        if(!stewart_permits_motion(now)) {
            trip(uint32_t(now-stewart.last_ms)>=stewart_watchdog_ms?
                FaultTargetExpired:FaultPlatform,false);
            return;
        }
        const auto& c=stewart.calibration;
        float length=0, velocity=0;
        if(!stewart_feedback(length,velocity)) {
            trip(FaultPlatform,false);
            return;
        }
        if(length<c.minimum_mm || length>c.maximum_mm) {
            trip(FaultLength,false);
            return;
        }
        if(!motors[0].is_armed_)return;
        stewart.was_armed=true;
        const auto target=stewart.pending;
        // Accepted execution times have a bounded positive offset <2^31.
        const uint32_t elapsed=now-target.time_ms;
        if(!target.frame || elapsed>=0x80000000u)return;
        if(elapsed>stewart_lateness_ms) {
            trip(FaultTargetExpired,false);
            return;
        }

        auto& a=axes[0];
        auto& controller=a.controller_;
        controller.input_pos_=c.reference_turns+(target.length_mm-c.reference_mm)/c.mm_per_turn;
        controller.input_vel_=target.velocity_mm_s/c.mm_per_turn;
        controller.input_torque_=0;
        controller.input_pos_updated();
        a.watchdog_feed();
        stewart.applied=target;
        stewart.last_ms=now;
        stewart.pending={};
    }
}

void stewart_restore_locked() {
    if(!stewart.modes_set)return;
    auto& a=axes[0];
    auto& c=a.controller_;
    const auto actual=a.encoder_.pos_estimate_.any();
    const float hold=actual && std::isfinite(*actual)?*actual:0.0f;
    c.input_pos_=c.pos_setpoint_=hold;
    c.input_vel_=c.input_torque_=0;
    c.reset();
    c.input_pos_updated();
    c.config_.control_mode=stewart.control_mode;
    c.config_.input_mode=stewart.input_mode;
    c.config_.vel_limit=stewart.saved_velocity_limit;
    c.config_.enable_vel_limit=stewart.saved_velocity_limit_enabled;
    a.config_.watchdog_timeout=stewart.saved_watchdog_timeout;
    if(stewart.saved_watchdog)a.watchdog_feed();
    a.config_.enable_watchdog=stewart.saved_watchdog;
    stewart.modes_set=false;
}

void stewart_drop_locked() {
    stewart_restore_locked();
    stewart={};
    __atomic_store_n(&stewart_session,0,__ATOMIC_RELEASE);
}

void stewart_update() {
    if(!stewart_owned())return;
    CRITICAL_SECTION() {
        if(!quiescent_axis() || stewart.phase==StewartPhase::Enabled)return;
        // Closing the host COM handle need not trip the USB disconnect callback.
        // Reclaim the stopped lease without clearing the latched fault.
        const bool abandoned_usb=stewart.port==platform_usb_port &&
            (stewart.phase==StewartPhase::Fault || stewart.phase==StewartPhase::Stopping);
        const bool expired=(stewart.phase==StewartPhase::Prepared || abandoned_usb) &&
            uint32_t(HAL_GetTick()-stewart.last_ms)>=stewart_prepare_ms;
        if(stewart.disconnected || expired) {
            stewart_drop_locked();
        } else {
            stewart_restore_locked();
        }
    }
}

bool stewart_calibration_valid(const StewartCalibration& c) {
    if(!std::isfinite(c.reference_mm) || !std::isfinite(c.reference_turns) ||
       !std::isfinite(c.minimum_mm) || !std::isfinite(c.maximum_mm) ||
       !std::isfinite(c.mm_per_turn) || c.mm_per_turn==0 ||
       !std::isfinite(c.speed_mm_s) || !(c.speed_mm_s>0) ||
       !std::isfinite(c.acceleration_mm_s2) || !(c.acceleration_mm_s2>0))return false;
    return c.minimum_mm>0 && c.maximum_mm>c.minimum_mm &&
        c.reference_mm>=c.minimum_mm && c.reference_mm<=c.maximum_mm &&
        std::isfinite(c.reference_turns+(c.minimum_mm-c.reference_mm)/c.mm_per_turn) &&
        std::isfinite(c.reference_turns+(c.maximum_mm-c.reference_mm)/c.mm_per_turn) &&
        std::isfinite(c.speed_mm_s/std::fabs(c.mm_per_turn)) &&
        std::isfinite(c.acceleration_mm_s2*0.2f);
}

Result stewart_prepare(unsigned port,const wire::Frame& request) {
    if(request.length!=32)return Result::InvalidConfig;
    const uint32_t epoch=wire::u32(request.payload);
    const auto* p=request.payload;
    const StewartCalibration calibration{
        bench_real(p+4),bench_real(p+8),bench_real(p+12),bench_real(p+16),
        bench_real(p+20),bench_real(p+24),bench_real(p+28)};
    if(!epoch || !stewart_calibration_valid(calibration))return Result::InvalidConfig;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current(port))return Result::Stale;
        if(stewart_owned() || bench_owned() || usb_open_owned() || owner_session || native_writers || !quiescent_axis())return Result::Busy;
        auto& a=axes[0];
        const auto& e=a.encoder_;
        const float velocity_limit=a.controller_.config_.vel_limit;
        if((port==bench_port && (active_network_slot<1 || active_network_slot>6)) ||
           !hardware_ready() || !bench_voltage_ok() ||
           !stewart_limits_ok() || !a.min_endstop_.config_.enabled || !a.max_endstop_.config_.enabled ||
           !a.homing_.is_homed || !a.motor_.is_calibrated_ || !e.is_ready_ ||
           (e.config_.direction!=1 && e.config_.direction!=-1) || !native_training_compatible() ||
           a.controller_.config_.circular_setpoints ||
           !std::isfinite(velocity_limit) || !(velocity_limit>0))return Result::Inhibited;
        if(calibration.speed_mm_s/std::fabs(calibration.mm_per_turn)>velocity_limit)return Result::InvalidConfig;
        stewart.calibration=calibration;
        float length=0, velocity=0;
        if(!stewart_feedback(length,velocity) || length<calibration.minimum_mm ||
           length>calibration.maximum_mm) {
            stewart.calibration={};
            return Result::Inhibited;
        }
        stewart.phase=StewartPhase::Prepared;
        stewart.epoch=epoch;
        stewart.port=port;
        stewart.last_ms=HAL_GetTick();
        __atomic_store_n(&stewart_session,request.session,__ATOMIC_RELEASE);
        return Result::Ok;
    }
    return Result::Inhibited;
}

Result stewart_enable(uint32_t now) {
    if(stewart.phase!=StewartPhase::Prepared)return Result::InvalidState;
    if(uint32_t(now-stewart.last_ms)>=stewart_prepare_ms)return Result::Stale;
    auto& a=axes[0];
    auto& c=a.controller_;
    const auto& calibration=stewart.calibration;
    float length=0, velocity=0;
    if(!quiescent_axis() || !hardware_ready() || !bench_voltage_ok() || !stewart_limits_ok() ||
       !stewart_feedback(length,velocity) || length<calibration.minimum_mm ||
       length>calibration.maximum_mm)return Result::Inhibited;

    stewart.control_mode=c.config_.control_mode;
    stewart.input_mode=c.config_.input_mode;
    stewart.saved_velocity_limit=c.config_.vel_limit;
    stewart.saved_velocity_limit_enabled=c.config_.enable_vel_limit;
    stewart.saved_watchdog=a.config_.enable_watchdog;
    stewart.saved_watchdog_timeout=a.config_.watchdog_timeout;
    stewart.modes_set=true;
    c.config_.control_mode=Controller::CONTROL_MODE_POSITION_CONTROL;
    c.config_.input_mode=Controller::INPUT_MODE_PASSTHROUGH;
    c.config_.vel_limit=calibration.speed_mm_s/std::fabs(calibration.mm_per_turn);
    c.config_.enable_vel_limit=true;
    const float hold=*a.encoder_.pos_estimate_.any();
    c.input_pos_=c.pos_setpoint_=hold;
    c.input_vel_=c.input_torque_=0;
    c.reset();
    c.input_pos_updated();
    a.config_.watchdog_timeout=stewart_watchdog_ms/1000.0f;
    a.watchdog_feed();
    a.config_.enable_watchdog=true;
    stewart.applied={0,now,length,0};
    stewart.last_ms=now;
    stewart.phase=StewartPhase::Enabled;
    a.requested_state_=Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    return Result::Ok;
}

Result stewart_setpoint(const wire::Frame& request,uint32_t now) {
    if(!stewart_permits_motion(now) || !motors[0].is_armed_)return Result::InvalidState;
    const StewartTarget target{wire::u32(request.payload+4),wire::u32(request.payload+8),
        bench_real(request.payload+12),bench_real(request.payload+16)};
    const auto& calibration=stewart.calibration;
    const uint32_t lead=target.time_ms-now;
    if(!lead || lead>stewart_lookahead_ms || target.frame<=stewart.applied.frame)
        return Result::Stale;
    if(stewart.pending.frame)return Result::Busy;
    const uint32_t delta_ms=target.time_ms-stewart.applied.time_ms;
    if(!delta_ms || delta_ms>stewart_max_interval_ms)return Result::Stale;
    const float dt=delta_ms*0.001f;
    if(!std::isfinite(target.length_mm) || !std::isfinite(target.velocity_mm_s) ||
       target.length_mm<calibration.minimum_mm || target.length_mm>calibration.maximum_mm ||
       std::fabs(target.velocity_mm_s)>calibration.speed_mm_s ||
       std::fabs(target.length_mm-stewart.applied.length_mm)>calibration.speed_mm_s*dt+0.0001f ||
       std::fabs(target.velocity_mm_s-stewart.applied.velocity_mm_s)>calibration.acceleration_mm_s2*dt+0.0001f)
        return Result::InvalidConfig;
    stewart.pending=target;
    return Result::Ok;
}

Result stewart_status(const wire::Frame& request,wire::Writer& reply) {
    if(request.length)return Result::InvalidConfig;
    uint32_t now=0, phase=0, epoch=0, frame=0, flags=0, faults=0;
    float length=0, velocity=0;
    CRITICAL_SECTION() {
        const bool valid=stewart_feedback(length,velocity);
        if(!valid)length=velocity=0;
        now=HAL_GetTick();
        phase=uint32_t(stewart.phase);epoch=stewart.epoch;frame=stewart.applied.frame;
        flags=(valid?1u:0u) | (motors[0].is_armed_?2u:0u) | (board_access::gate_ready()?4u:0u) |
            (axes[0].homing_.is_homed?8u:0u) | (quiescent_axis()?16u:0u);
        faults=latched | (odrv.any_error()?FaultPlatform:0u);
    }
    reply.word(1);reply.word(now);reply.word(phase);reply.word(epoch);
    reply.word(frame);reply.word(flags);reply.word(faults);
    reply.real(length);reply.real(velocity);
    return Result::Ok;
}

Result motion_command(void* context,unsigned port,const wire::Frame& request,wire::Writer& reply) {
    if(wire::is_open_command(request.command))
        return platform_transport(port)?usb_open_command(port,request,reply):Result::Unsupported;
    if(!wire::is_platform_command(request.command))return bench_command(context,port,request,reply);
    if(!platform_transport(port))return Result::Unsupported;
    const auto cmd=static_cast<wire::Command>(request.command);
    if(cmd==wire::Command::PlatformStatus)return stewart_status(request,reply);
    if(cmd==wire::Command::PlatformPrepare)return stewart_prepare(port,request);
    if(request.length!=(cmd==wire::Command::PlatformSetpoint?20u:4u))return Result::InvalidConfig;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current(port))return Result::Stale;
        if(!stewart_owned() || stewart.port!=port || stewart_session!=request.session ||
           stewart.epoch!=wire::u32(request.payload))return Result::NotOwner;
        const uint32_t now=HAL_GetTick();
        switch(cmd) {
            case wire::Command::PlatformEnable:return stewart_enable(now);
            case wire::Command::PlatformSetpoint:return stewart_setpoint(request,now);
            case wire::Command::PlatformStop:
                if(stewart.phase==StewartPhase::Fault || stewart.phase==StewartPhase::Stopping)
                    return Result::Ok;
                stewart.phase=StewartPhase::Stopping;
                stewart.last_ms=now;
                stewart.pending={};
                ++fault_generation;command_boundary();
                if(!quiescent_axis()) {
                    axes[0].requested_state_=Axis::AXIS_STATE_IDLE;
                    motors[0].disarm();
                }
                return Result::Ok;
            case wire::Command::PlatformRelease:
                if(stewart.phase==StewartPhase::Enabled || !quiescent_axis())return Result::Busy;
                stewart_drop_locked();
                return Result::Ok;
            default:return Result::Unsupported;
        }
    }
    return Result::Inhibited;
}

bool motion_session_active(void* context,unsigned port,uint32_t session) {
    if(bench_session_active(context,port,session))return true;
    CRITICAL_SECTION() {
        if(usb_open.port==port && session && __atomic_load_n(&usb_open_session,__ATOMIC_ACQUIRE)==session)
            return true;
        return session && stewart.port==port &&
            __atomic_load_n(&stewart_session,__ATOMIC_ACQUIRE)==session;
    }
    return false;
}
