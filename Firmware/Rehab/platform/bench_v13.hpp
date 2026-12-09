// Private V1.3 TCP bench adapter, included inside the platform namespace.
// The RH safety task admits requests. The same short interrupt exclusion
// protects the run from disconnect, STOP and ISR expiry through restoration.
constexpr float bench_max_velocity=450.0f, bench_max_distance=6000.0f;
constexpr uint32_t bench_max_duration_ms=1350000;

bool bench_voltage_ok() {
    const float low=odrv.config_.dc_bus_undervoltage_trip_level;
    const float high=odrv.config_.dc_bus_overvoltage_trip_level;
    const float voltage=vbus_voltage;
    return 0.0f<low && low<voltage && voltage<high && std::isfinite(high);
}

bool bench_motor_ready() {
    const auto& a=axes[0];
    const auto& m=motors[0];
    return hardware_ready() && bench_voltage_ok() && m.is_calibrated_ &&
        m.config_.motor_type==Motor::MOTOR_TYPE_HIGH_CURRENT &&
        (a.encoder_.config_.direction==1 || a.encoder_.config_.direction==-1) &&
        !a.config_.enable_step_dir && !a.step_dir_active_;
}

bool bench_dispatch_current(unsigned port=bench_port) {
    return !(disconnect_bits&(1u<<port)) && (!dispatching_command ||
        (dispatch_port==port && dispatch_epoch==owner_epoch &&
         dispatch_fault_generation==fault_generation &&
         dispatch_transport_generation==transport_generation[port]));
}

bool bench_start_allowed_now() {
    const uint32_t now=HAL_GetTick();
    return bench.phase==BenchPhase::Active && hardware_ready() && bench_voltage_ok() &&
        uint32_t(now-bench.heartbeat_ms)<bench_heartbeat_ms && uint32_t(now-bench.started_ms)<bench.duration_ms;
}

void bench_stop_locked(BenchEnd outcome,uint32_t fault=0) {
    if(bench.phase!=BenchPhase::Active)return;
    bench.phase=BenchPhase::Stopping;
    bench.outcome=outcome;
    if(fault) {
        trip(fault);
    } else {
        // Also invalidate a start already waiting behind this stop.
        ++fault_generation;
        command_boundary();
        axes[0].requested_state_=Axis::AXIS_STATE_IDLE;
        motors[0].disarm();
    }
}

void bench_guard() {
    CRITICAL_SECTION() {
        if(bench.phase!=BenchPhase::Active)return;
        // Native watchdog and HAL ticks have different timing granularity.
        // Either clock can be the first to observe a heartbeat expiry.
        if(uint32_t(axes[0].error_)&uint32_t(Axis::ERROR_WATCHDOG_TIMER_EXPIRED)) {
            bench_stop_locked(BenchEnd::Heartbeat,FaultHeartbeat);
        } else if(!hardware_ready() || !bench_voltage_ok()) {
            bench_stop_locked(BenchEnd::Fault,FaultPlatform);
        } else if(!quiescent_axis()) {
            const uint32_t now=HAL_GetTick();
            if(uint32_t(now-bench.heartbeat_ms)>=bench_heartbeat_ms) {
                bench_stop_locked(BenchEnd::Heartbeat,FaultHeartbeat);
            } else if(uint32_t(now-bench.started_ms)>=bench.duration_ms) {
                bench_stop_locked(BenchEnd::Deadline,FaultStopTimeout);
            } else if(motors[0].is_armed_) {
                bench.seen_armed=true;
            }
        }
    }
}

void bench_update() {
    if(!bench_owned())return;
    CRITICAL_SECTION() {
        if(!quiescent_axis())return;
        auto& a=axes[0];
        if(bench.phase==BenchPhase::Active) {
            const float travelled=a.open_loop_controller_.total_distance_.any().value_or(0.0f);
            const float distance=a.config_.general_lockin.finish_distance;
            if(!hardware_ready() || !bench.seen_armed || !std::isfinite(travelled) ||
               (distance>0.0f ? travelled<distance : travelled>distance)) {
                bench_stop_locked(BenchEnd::Fault,FaultPlatform);
                return;
            }
            bench.outcome=BenchEnd::Complete;
        }
        a.config_.general_lockin=bench.saved_lockin;
        a.config_.watchdog_timeout=bench.saved_watchdog_timeout;
        if(bench.saved_watchdog)a.watchdog_feed();
        a.config_.enable_watchdog=bench.saved_watchdog;
        bench.phase=BenchPhase::Idle;
        __atomic_store_n(&bench_session,0,__ATOMIC_RELEASE);
    }
}

float bench_real(const uint8_t* data) {
    const auto bits=wire::u32(data);
    float value;
    std::memcpy(&value,&bits,sizeof(value));
    return value;
}

bool bench_parameters_valid(const Axis::LockinConfig_t& config,uint32_t duration_ms) {
    const float speed=std::fabs(config.vel), distance=std::fabs(config.finish_distance);
    const float current_ramp=config.current/config.ramp_time;
    if(!(0.0f<speed && speed<=bench_max_velocity && 0.0f<distance && distance<=bench_max_distance) ||
       (config.vel>0.0f)!=(config.finish_distance>0.0f) ||
       !(config.accel>0.0f) || !std::isfinite(config.accel) ||
       !(config.current>0.0f && config.ramp_time>0.0f && current_ramp>0.0f) ||
       !std::isfinite(current_ramp) || !duration_ms || duration_ms>bench_max_duration_ms)return false;

    const double v=speed, d=distance, a=config.accel;
    const double ramp_distance=v*v/(2.0*a);
    const double expected=d<=ramp_distance ? std::sqrt(2.0*d/a) : v/a+(d-ramp_distance)/v;
    return std::max(expected,double(config.ramp_time))+0.3<=duration_ms/1000.0;
}

Result bench_start(const wire::Frame& request,wire::Writer& reply) {
    if(request.length!=24)return Result::InvalidConfig;
    Axis::LockinConfig_t config;
    config.vel=bench_real(request.payload);
    config.finish_distance=bench_real(request.payload+4);
    config.current=bench_real(request.payload+8);
    config.accel=bench_real(request.payload+12);
    config.ramp_time=bench_real(request.payload+16);
    config.finish_on_vel=false;
    config.finish_on_distance=true;
    config.finish_on_enc_idx=false;
    const uint32_t duration_ms=wire::u32(request.payload+20);
    if(!bench_parameters_valid(config,duration_ms))return Result::InvalidConfig;

    uint32_t id=0;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current())return Result::Stale;
        if(bench_owned() || stewart_owned() || usb_open_owned() || owner_session || native_writers || !quiescent_axis())return Result::Busy;
        auto& a=axes[0];
        auto& m=motors[0];
        if(!bench_motor_ready())return Result::Inhibited;
        if(!std::isfinite(m.config_.current_lim) || config.current>m.config_.current_lim)
            return Result::InvalidConfig;

        bench.saved_lockin=a.config_.general_lockin;
        bench.saved_watchdog=a.config_.enable_watchdog;
        bench.saved_watchdog_timeout=a.config_.watchdog_timeout;
        // Preserve the native field that open-loop distance mode doesn't use.
        config.ramp_distance=bench.saved_lockin.ramp_distance;
        a.config_.general_lockin=config;
        a.config_.watchdog_timeout=bench_heartbeat_ms/1000.0f;
        a.watchdog_feed();
        a.config_.enable_watchdog=true;
        if(!++bench.id)++bench.id;
        id=bench.id;
        bench.started_ms=bench.heartbeat_ms=HAL_GetTick();
        bench.duration_ms=duration_ms;
        bench.seen_armed=false;
        bench.outcome=BenchEnd::None;
        bench.phase=BenchPhase::Active;
        __atomic_store_n(&bench_session,request.session,__ATOMIC_RELEASE);
        a.requested_state_=Axis::AXIS_STATE_LOCKIN_SPIN;
    }
    reply.word(id);
    return Result::Ok;
}

Result bench_heartbeat(const wire::Frame& request) {
    if(request.length!=4)return Result::InvalidConfig;
    const uint32_t id=wire::u32(request.payload);
    CRITICAL_SECTION() {
        if(!bench_dispatch_current())return Result::Stale;
        if(!id || id!=bench.id || (bench_session && bench_session!=request.session))return Result::NotOwner;
        if(!bench_start_allowed_now())return Result::InvalidState;
        bench.heartbeat_ms=HAL_GetTick();
        axes[0].watchdog_feed();
    }
    return Result::Ok;
}

Result bench_stop(const wire::Frame& request) {
    if(request.length)return Result::InvalidConfig;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current())return Result::Stale;
        if(owner_session || stewart_owned() || usb_open_owned())return Result::Busy;
        if(bench_owned()) {
            if(bench_session!=request.session)return Result::NotOwner;
            bench_stop_locked(BenchEnd::Stopped);
        } else if(!quiescent_axis()) {
            return Result::Busy;
        }
    }
    return Result::Ok;
}

Result bench_clear(unsigned port,const wire::Frame& request) {
    if(request.length)return Result::InvalidConfig;
    CRITICAL_SECTION() {
        if(!bench_dispatch_current(port))return Result::Stale;
        if(bench_owned() || stewart_owned() || usb_open_owned() || owner_session || native_writers || !quiescent_axis())return Result::Busy;
        if(stop_asserted() || !board_access::gate_ready() || !bench_voltage_ok())return Result::Inhibited;
        // Native clear includes the existing brake-arm and platform-clear paths.
        odrv.clear_errors();
        return hardware_ready() ? Result::Ok : Result::Inhibited;
    }
    return Result::Inhibited;
}

Result bench_status(const wire::Frame& request,wire::Writer& reply) {
    if(request.length)return Result::InvalidConfig;
    uint32_t state=0,pending=0,flags=0,direction=0,type=0,owner=0,phase=0,id=0,outcome=0,latch=0;
    uint32_t system=0,axis=0,encoder=0,controller=0,drv=0;
    float voltage=0,low=0,high=0,current=0;
    uint64_t motor=0;
    CRITICAL_SECTION() {
        const auto& a=axes[0];
        const auto& m=motors[0];
        state=uint32_t(a.current_state_);pending=uint32_t(a.requested_state_);
        flags=(m.is_armed_?1u:0u) | (m.is_calibrated_?2u:0u) | (board_access::gate_ready()?4u:0u) |
            (stop_asserted()?8u:0u) | (!hardware_ready()?16u:0u) |
            ((a.config_.enable_step_dir || a.step_dir_active_)?32u:0u);
        direction=uint32_t(a.encoder_.config_.direction);type=uint32_t(m.config_.motor_type);
        owner=owner_session?1u:0u;phase=uint32_t(bench.phase);
        id=bench.id;outcome=uint32_t(bench.outcome);latch=latched;
        voltage=vbus_voltage;low=odrv.config_.dc_bus_undervoltage_trip_level;
        high=odrv.config_.dc_bus_overvoltage_trip_level;current=m.config_.current_lim;
        system=uint32_t(odrv.error_);axis=uint32_t(a.error_);motor=uint64_t(m.error_);
        encoder=uint32_t(a.encoder_.error_);controller=uint32_t(a.controller_.error_);drv=a.last_drv_fault_;
    }
    reply.word(board_access::revision);reply.word(REHAB_STAGE);
    reply.word(state);reply.word(pending);reply.word(flags);reply.word(direction);
    reply.word(type);reply.word(owner);reply.word(phase);reply.word(id);reply.word(outcome);reply.word(latch);
    reply.real(voltage);reply.real(low);reply.real(high);reply.real(current);
    reply.word(system);reply.word(axis);reply.word(uint32_t(motor));reply.word(uint32_t(motor>>32));
    reply.word(encoder);reply.word(controller);reply.word(drv);
    return Result::Ok;
}

bool bench_session_active(void*,unsigned port,uint32_t session) {
    return port==bench_port && session && __atomic_load_n(&bench_session,__ATOMIC_ACQUIRE)==session;
}

Result bench_command(void*,unsigned port,const wire::Frame& request,wire::Writer& reply) {
    const auto cmd=static_cast<wire::Command>(request.command);
    if(cmd==wire::Command::BenchStatus)return platform_transport(port)?bench_status(request,reply):Result::Unsupported;
    if(cmd==wire::Command::BenchClearFaults)return platform_transport(port)?bench_clear(port,request):Result::Unsupported;
    if(port!=bench_port)return Result::Unsupported;
    switch(cmd) {
        case wire::Command::BenchStart:return bench_start(request,reply);
        case wire::Command::BenchHeartbeat:return bench_heartbeat(request);
        case wire::Command::BenchStop:return bench_stop(request);
        default:return Result::Unsupported;
    }
}
