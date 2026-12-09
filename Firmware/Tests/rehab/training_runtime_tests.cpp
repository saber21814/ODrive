#define TRAINING_FIXTURE_ONLY
#include "native_runtime_tests.cpp"

static uint32_t sequence=1,session=0;
static rw::Frame request(rw::Command command,unsigned port=0,uint32_t other_session=0,
                         const uint8_t* payload=nullptr,uint16_t size=0) {
    rw::Frame frame;frame.command=uint16_t(command);frame.session=other_session?other_session:session;
    frame.sequence=++sequence;frame.length=size;if(size)std::memcpy(frame.payload,payload,size);
    uint8_t bytes[rw::kMaxFrame];auto n=rw::encode(frame,bytes,sizeof(bytes));
    rp::receive_bytes(port,bytes,n);
    // Real runtime bounds parsing to 64 bytes/transport/tick.
    for(unsigned i=0;i<6;++i)rp::service_transports();
    auto out=replies(port);CHECK(out.size()==1);return out[0];
}
static void boot() {
    reset_runtime();axes[0].step_dir_active_=false;rp::latest_force={};
    rp::early_init();idle_native();rp::control_hook();sequence=1;
    ++mock_rng.DR;submit(0,rw::Command::Hello);auto out=replies(0);CHECK(out.size()==1);session=out[0].session;
}
static void step(unsigned ms=1,bool valid=true) {
    mock_now_ms+=ms;rp::control_hook();rp::latest_force.valid=valid;
    rp::latest_force.timestamp_us=rp::now_us();++rp::latest_force.sequence;
    rp::training_update(rp::now_us());rp::training_publish();
}
static void configure() {
    rehab::Config config;
    config.radius_m=.02f;config.motor_turns_per_drum_turn=2;config.efficiency=.8f;
    config.force_scale_n_per_count=.001f;config.min_length_m=-2;config.max_length_m=2;
    config.max_speed_m_s=1;config.max_force_n=200;config.max_torque_nm=2;config.torque_slew_nm_s=2;
    config.concentric_force_n=20;config.eccentric_force_n=10;config.speed_limit_m_s=.4f;
    // Exercise the actual wire config IDs and atomic commit, not a bypass.
    for(unsigned first=0;first<rw::config_field_count();first+=8){
        uint8_t payload[64]{};unsigned count=std::min(8u,unsigned(rw::config_field_count())-first);
        for(unsigned i=0;i<count;++i){uint16_t type;uint32_t bits;
            CHECK(rw::get_config_field(config,first+i,type,bits));
            rw::put16(payload+8*i,uint16_t(first+i));rw::put16(payload+8*i+2,type);rw::put32(payload+8*i+4,bits);
        }
        CHECK(result_code(request(rw::Command::SetConfig,0,0,payload,uint16_t(count*8)))==0);
    }
    CHECK(result_code(request(rw::Command::CommitConfig))==0);
    rp::latest_force.raw=10000;step();
}
static void acquire_configured() {
    boot();CHECK(result_code(request(rw::Command::Acquire))==0);configure();
}
static void start_training() {
    CHECK(result_code(request(rw::Command::Enable))==0);
    CHECK(!rp::target.enable && !motors[0].is_armed_ && axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED);
    uint8_t mode[4]{};CHECK(result_code(request(rw::Command::Start,0,0,mode,4))==0);
    CHECK(rp::target.enable && rp::training_modes_set && rp::motor_may_arm());
    CHECK(axes[0].requested_state_==Axis::AXIS_STATE_CLOSED_LOOP_CONTROL);
    axes[0].requested_state_=Axis::AXIS_STATE_UNDEFINED;axes[0].current_state_=Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    motors[0].is_armed_=true;step();rp::control_hook();
}
static void native_isolation() {
    boot();
    for(auto mode:{Controller::CONTROL_MODE_TORQUE_CONTROL,Controller::CONTROL_MODE_VELOCITY_CONTROL,Controller::CONTROL_MODE_POSITION_CONTROL}){
        controllers[0].config_.control_mode=mode;controllers[0].input_torque_=.7f;controllers[0].input_vel_=3;
        controllers[0].torque_output_=.4f;motors[0].is_armed_=true;
        step(5000,false);rp::post_controller_hook();rp::fast_guard();rp::disconnected(2);worker_once();
        CHECK(controllers[0].config_.control_mode==mode && controllers[0].input_torque_==.7f && controllers[0].input_vel_==3);
        CHECK(controllers[0].torque_output_.present().value()==.4f && motors[0].is_armed_);
        CHECK(!rp::latched && axes[0].watchdog_feeds==0 && !rp::engine.status().faults);
    }
    idle_native();
    for(unsigned state:{4u,7u,8u,9u})CHECK(rp::axis_request_allowed(state));
    Property<float> native_parameter{&motors[0].config_.current_lim};native_parameter.exchange(3.2f);
    CHECK(motors[0].config_.current_lim==3.2f);
    CHECK(result_code(request(rw::Command::CommitConfig))==uint32_t(Result::NotOwner));
    for(unsigned cmd=22;cmd<=26;++cmd)CHECK(result_code(request(static_cast<rw::Command>(cmd)))==uint32_t(Result::Unsupported));
    CHECK(request(rw::Command::Status).length==64 && request(rw::Command::Diagnostics).length==256);
}
static void admission_and_exit() {
    boot();
    motors[0].is_armed_=true;CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));idle_native();
    axes[0].requested_state_=Axis::AXIS_STATE_MOTOR_CALIBRATION;
    CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));idle_native();
    axes[0].task_chain_[2]=Axis::AXIS_STATE_MOTOR_CALIBRATION;axes[0].task_chain_[1]=Axis::AXIS_STATE_IDLE;
    CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));idle_native();
    {rehab::NativeWriteGuard admitted;CHECK(bool(admitted));CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));}
    axes[0].config_.enable_step_dir=true;CHECK(result_code(request(rw::Command::Acquire))!=0);axes[0].config_.enable_step_dir=false;
    axes[0].config_.enable_sensorless_mode=true;CHECK(result_code(request(rw::Command::Acquire))!=0);axes[0].config_.enable_sensorless_mode=false;
    axes[0].step_dir_active_=true;CHECK(result_code(request(rw::Command::Acquire))!=0);axes[0].step_dir_active_=false;
    controllers[0].anticogging_valid_=controllers[0].config_.anticogging.anticogging_enabled=true;
    CHECK(result_code(request(rw::Command::Acquire))!=0);controllers[0].anticogging_valid_=false;
    encoders[0].config_.mode=Encoder::MODE_HALL;CHECK(result_code(request(rw::Command::Acquire))!=0);encoders[0].config_.mode=Encoder::MODE_INCREMENTAL;
    controllers[0].config_.control_mode=Controller::CONTROL_MODE_VELOCITY_CONTROL;
    controllers[0].config_.input_mode=Controller::INPUT_MODE_VEL_RAMP;
    CHECK(result_code(request(rw::Command::Acquire))==0);
    CHECK(!rehab::native_input_allowed() && !rp::target.enable && !rp::motor_may_arm());
    Property<float> native_parameter{&motors[0].config_.current_lim};float old=motors[0].config_.current_lim;
    native_parameter.exchange(200);CHECK(motors[0].config_.current_lim==old && rp::native_rejected);
    CHECK(result_code(request(rw::Command::Enable))!=0);configure();
    motors[0].is_calibrated_=false;CHECK(result_code(request(rw::Command::Enable))==uint32_t(Result::Inhibited));motors[0].is_calibrated_=true;
    encoders[0].is_ready_=false;CHECK(result_code(request(rw::Command::Enable))==uint32_t(Result::Inhibited));encoders[0].is_ready_=true;
    start_training();CHECK(controllers[0].config_.control_mode==Controller::CONTROL_MODE_TORQUE_CONTROL);
    CHECK(controllers[0].config_.input_mode==Controller::INPUT_MODE_PASSTHROUGH && axes[0].watchdog_feeds>0);
    CHECK(result_code(request(rw::Command::Release))==uint32_t(Result::Busy));
    CHECK(result_code(request(rw::Command::Finish))==0);
    for(unsigned i=0;i<15;++i)step(); // Slew to zero, request actual native idle.
    CHECK(!rp::target.enable && axes[0].requested_state_==Axis::AXIS_STATE_IDLE);
    idle_native();step();CHECK(rp::engine.status().state==rehab::State::Standby);
    encoders[0].pos_estimate_=1.25f;controllers[0].vel_integrator_torque_=3;
    CHECK(result_code(request(rw::Command::Release))==0);
    CHECK(!rp::owner_session && !motors[0].is_armed_ && rehab::native_input_allowed());
    CHECK(controllers[0].config_.control_mode==Controller::CONTROL_MODE_VELOCITY_CONTROL && controllers[0].config_.input_mode==Controller::INPUT_MODE_VEL_RAMP);
    CHECK(controllers[0].input_torque_==0 && controllers[0].input_vel_==0 && controllers[0].vel_integrator_torque_==0 && controllers[0].input_pos_==1.25f);
    CHECK(axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED);
}
static void faults_and_sessions() {
    acquire_configured();start_training();
    rp::disconnected(2);rp::service_transports();CHECK(motors[0].is_armed_ && !rp::latched);
    rp::disconnected(0);CHECK(!motors[0].is_armed_ && rp::owner_session==session);
    rp::service_transports();step();CHECK(rp::engine.status().faults & rehab::FaultHeartbeat);
    idle_native();++mock_rng.DR;submit(0,rw::Command::Hello);auto hello=replies(0);CHECK(hello.size()==1);
    uint32_t old=session;session=hello[0].session;CHECK(session!=old);
    CHECK(result_code(request(rw::Command::Enable,0,old))!=0);
    CHECK(result_code(request(rw::Command::ClearFaults))==0);CHECK(!rp::owner_session && !rp::latched && !motors[0].is_armed_);
    acquire_configured();start_training();step(300);
    CHECK(!motors[0].is_armed_ && rp::owner_session && (rp::latched & rehab::FaultHeartbeat));
    idle_native();CHECK(result_code(request(rw::Command::Release))==uint32_t(Result::Faulted));
    CHECK(result_code(request(rw::Command::ClearFaults))==0);
    CHECK(rp::owner_session && !rp::target.enable && !motors[0].is_armed_);
    CHECK(result_code(request(rw::Command::Release))==0);
    acquire_configured();start_training();
    mock_gpio_c.IDR=0;stop_callback(nullptr);CHECK(!motors[0].is_armed_ && rp::owner_session);
    idle_native();CHECK(result_code(request(rw::Command::ClearFaults))!=0);
    mock_gpio_c.IDR=GPIO_PIN_4;gate_ready=true;step();CHECK(!rp::motor_may_arm());
    CHECK(result_code(request(rw::Command::ClearFaults))==0);CHECK(!rp::target.enable && !motors[0].is_armed_);
    // Re-trigger during native clear; generation guard must keep the latch.
    rp::trip(rehab::FaultStop);idle_native();step();
    clear_injection=[](){rp::physical_stop(true);};
    CHECK(result_code(request(rw::Command::ClearFaults))!=0);CHECK(rp::latched && rp::owner_session);
    clear_injection=nullptr;
}
static void old_generation() {
    boot();rw::PendingCommand queued{};queued.port=0;queued.frame.command=uint16_t(rw::Command::Enable);
    queued.frame.session=session;queued.frame.sequence=100;queued.received_us=rp::now_us();
    queued.epoch=rp::owner_epoch;queued.fault_generation=rp::fault_generation;
    CHECK(result_code(request(rw::Command::Acquire))==0);
    CHECK(rp::commands.push(queued));rp::service_transports();auto out=replies(0);
    CHECK(out.size()==1 && result_code(out[0])==uint32_t(Result::Stale));
    // Cached duplicate Acquire remains idempotent after the ownership boundary.
    submit(0,rw::Command::Acquire,session,sequence);out=replies(0);
    CHECK(out.size()==1 && result_code(out[0])==0 && rp::owner_session==session);
    // Explicit native IDLE remains available despite other writes being denied.
    Property<Axis::AxisState> state{&axes[0].requested_state_};state.exchange(Axis::AXIS_STATE_IDLE);
    CHECK(rp::latched && !motors[0].is_armed_ && rp::owner_session);
}
static void mutation_race_and_replay() {
    acquire_configured();
    CHECK(result_code(request(rw::Command::Heartbeat))==0);
    const auto beat=rp::owner_heartbeat_us;const auto beat_sequence=sequence;
    mock_now_ms+=100;submit(0,rw::Command::Heartbeat,session,beat_sequence);
    auto out=replies(0);CHECK(out.size()==1 && result_code(out[0])==0);
    CHECK(rp::owner_heartbeat_us==beat); // A duplicate never extends the lease.
    step(151);CHECK(rp::latched & rehab::FaultHeartbeat);
    acquire_configured();
    rw::Frame in,response;in.command=uint16_t(rw::Command::Enable);in.session=session;in.sequence=++sequence;
    rp::dispatching_command=true;rp::dispatch_port=0;rp::dispatch_epoch=rp::owner_epoch;
    rp::dispatch_fault_generation=rp::fault_generation;rp::dispatch_transport_generation=rp::transport_generation[0];
    CriticalSectionContext::before_enter=[](){
        CriticalSectionContext::before_enter=nullptr;rp::trip(rehab::FaultStop);
    };
    // Invoke Service directly to inject between queue validation and mutation.
    rp::service.handle(0,in,response,rp::now_us(),rp::feedback);
    rp::dispatching_command=false;
    CHECK(result_code(response)==uint32_t(Result::Stale));
    CHECK(!rp::target.enable && rp::owner_session==session && !mock_primask);
    // A completed Finish cannot be confused with an external STOP fault.
    acquire_configured();start_training();
    CHECK(result_code(request(rw::Command::Pause))==0);
    for(unsigned i=0;i<15;++i)step();
    idle_native();step();
    CHECK(rp::engine.status().state==rehab::State::Paused && !rp::target.enable);
    CHECK(result_code(request(rw::Command::Resume))==0 && rp::target.enable);
    rp::trip(rehab::FaultStop);idle_native();step();
    CHECK(result_code(request(rw::Command::ClearFaults))==0);
    CHECK(result_code(request(rw::Command::Release))==0 && !rp::target.enable);
}
static void observers_and_deadlines() {
    acquire_configured();++mock_rng.DR;submit(2,rw::Command::Hello);auto hello=replies(2);CHECK(hello.size()==1);
    auto observer=hello[0].session;
    uint8_t value[8]{};rw::put32(value+4,0x3f800000);
    CHECK(result_code(request(rw::Command::SetConfig,2,observer,value,8))==uint32_t(Result::NotOwner));
    CHECK(result_code(request(rw::Command::CommitConfig,2,observer))==uint32_t(Result::NotOwner));
    CHECK(result_code(request(rw::Command::Enable,2,observer))==uint32_t(Result::NotOwner));
    uint8_t mode[4]{};CHECK(result_code(request(rw::Command::Start,2,observer,mode,4))==uint32_t(Result::NotOwner));
    auto control=controllers[0].config_.control_mode;auto input=controllers[0].config_.input_mode;
    CHECK(result_code(request(rw::Command::Enable))==0);
    CHECK(controllers[0].config_.control_mode==control && controllers[0].config_.input_mode==input);
    CHECK(result_code(request(rw::Command::Start,0,0,mode,4))==0);
    axes[0].requested_state_=Axis::AXIS_STATE_UNDEFINED;axes[0].current_state_=Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;motors[0].is_armed_=true;
    mock_now_ms+=21;rp::fast_guard();
    CHECK(!motors[0].is_armed_ && (rp::latched & rehab::FaultTargetExpired) && rp::owner_session);
    acquire_configured();start_training();rp::latest_force.valid=false;rp::control_hook();
    CHECK(!motors[0].is_armed_ && (rp::latched & rehab::FaultSensor) && rp::owner_session);
    acquire_configured();auto config=rp::engine.config();
    config.radius_m=1e10f;config.motor_turns_per_drum_turn=1e30f;config.encoder_turns_per_motor_turn=1e10f;
    CHECK(rp::engine.configure(config)==Result::Ok);rp::training_publish();
    CHECK(std::isfinite(rp::limits.metres_per_encoder_turn) && rp::limits.metres_per_encoder_turn>0);
}
static uint32_t tcp_hello() {
    ++mock_rng.DR;submit(2,rw::Command::Hello);
    const auto out=replies(2);
    CHECK(out.size()==1 && result_code(out[0])==0 && out[0].session);
    return out[0].session;
}

static std::array<uint8_t,24> bench_payload(float velocity=5,float distance=5,uint32_t duration=2000) {
    std::array<uint8_t,24> data{};
    rw::Writer w{data.data(),data.size()};
    w.real(velocity);w.real(distance);w.real(2.0f);w.real(25.0f);w.real(1.0f);w.word(duration);
    return data;
}

static uint32_t boot_bench() {
    boot();
    odrv.config_.dc_bus_undervoltage_trip_level=12;
    odrv.config_.dc_bus_overvoltage_trip_level=28;
    return tcp_hello();
}

static uint32_t start_bench(uint32_t tcp,const std::array<uint8_t,24>& data=bench_payload()) {
    const auto out=request(rw::Command::BenchStart,2,tcp,data.data(),uint16_t(data.size()));
    CHECK(result_code(out)==0 && out.length==8 && rw::u32(out.payload+4));
    return rw::u32(out.payload+4);
}

static void arm_bench() {
    auto& a=axes[0];
    CHECK(a.requested_state_==Axis::AXIS_STATE_LOCKIN_SPIN);
    CHECK(rp::axis_request_allowed(Axis::AXIS_STATE_LOCKIN_SPIN) && !rp::motor_may_arm());
    a.current_state_=Axis::AXIS_STATE_LOCKIN_SPIN;
    a.requested_state_=Axis::AXIS_STATE_UNDEFINED;
    CHECK(rp::motor_may_arm());
    motors[0].is_armed_=true;
    rp::fast_guard();
}

static void bench_start_finish_and_stop() {
    const auto tcp=boot_bench();
    auto& a=axes[0];
    a.config_.general_lockin.current=0.8f;
    a.config_.general_lockin.finish_on_enc_idx=true;
    a.config_.watchdog_timeout=2.7f;
    a.config_.enable_watchdog=false;
    encoders[0].config_.direction=-1;
    motors[0].error_=uint64_t{1}<<35;
    auto status=request(rw::Command::BenchStatus,2,tcp);
    CHECK(result_code(status)==0 && status.length==96 && rw::u32(status.payload+4)==0x1301);
    CHECK(rw::u32(status.payload+8)==6 && rw::u32(status.payload+24)==UINT32_MAX);
    CHECK(rw::u32(status.payload+76)==0 && rw::u32(status.payload+80)==8);
    motors[0].error_=0;
    CHECK(result_code(request(rw::Command::BenchStatus))==0);
    CHECK(result_code(request(rw::Command::BenchStart))==uint32_t(Result::Unsupported));
    CHECK(result_code(request(rw::Command::BenchStop,2,tcp))==0);
    for(const auto& data : {bench_payload(5,-5),bench_payload(451,5),
            bench_payload(5,6001),bench_payload(5,5,500),bench_payload(NAN,5)}) {
        CHECK(result_code(request(rw::Command::BenchStart,2,tcp,data.data(),24))==uint32_t(Result::InvalidConfig));
    }
    const auto data=bench_payload(-450,-6000,1350000);
    {
        rehab::NativeWriteGuard admitted;
        CHECK(bool(admitted));
        CHECK(result_code(request(rw::Command::BenchStart,2,tcp,data.data(),24))==uint32_t(Result::Busy));
    }
    const auto id=start_bench(tcp,data);
    CHECK(!rehab::native_input_allowed() && !rp::axis_request_allowed(Axis::AXIS_STATE_MOTOR_CALIBRATION));
    CHECK(a.config_.general_lockin.vel==-450 && a.config_.general_lockin.finish_distance==-6000);
    CHECK(a.config_.general_lockin.finish_on_distance && !a.config_.general_lockin.finish_on_enc_idx);
    CHECK(a.config_.enable_watchdog && a.config_.watchdog_timeout==1);
    CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));
    rw::Frame hello;
    hello.command=uint16_t(rw::Command::Hello);
    rp::handle_frame(2,hello,status);
    CHECK(result_code(status)==uint32_t(Result::Busy));
    arm_bench();
    a.open_loop_controller_.total_distance_=-6000.5f;
    idle_native();rp::bench_update();
    status=request(rw::Command::BenchStatus,2,tcp);
    CHECK(rw::u32(status.payload+36)==0 && rw::u32(status.payload+40)==id &&
          rw::u32(status.payload+44)==1 && rw::u32(status.payload+48)==0);
    CHECK(rehab::native_input_allowed() && !a.config_.enable_watchdog && a.config_.watchdog_timeout==2.7f);
    CHECK(a.config_.general_lockin.current==0.8f && a.config_.general_lockin.finish_on_enc_idx);

    uint8_t beat[4]{};
    rw::put32(beat,id);
    CHECK(result_code(request(rw::Command::BenchHeartbeat,2,tcp,beat,4))==uint32_t(Result::InvalidState));
    start_bench(tcp);
    CHECK(result_code(request(rw::Command::BenchStop,2,tcp))==0);
    CHECK(!rp::motor_may_arm() && !rp::latched && !motors[0].is_armed_);
    CHECK(a.requested_state_==Axis::AXIS_STATE_IDLE && !rehab::native_input_allowed());
    idle_native();rp::bench_update();
    status=request(rw::Command::BenchStatus,2,tcp);
    CHECK(rw::u32(status.payload+36)==0 && rw::u32(status.payload+44)==2 && rehab::native_input_allowed());
}

static void bench_expiry_and_races() {
    auto tcp=boot_bench();
    const auto data=bench_payload(5,5,3000);
    const auto id=start_bench(tcp,data);
    rw::Frame in,out;
    in.command=uint16_t(rw::Command::BenchStart);in.session=tcp;in.sequence=sequence;in.length=24;
    std::memcpy(in.payload,data.data(),24);
    rp::handle_frame(2,in,out);
    CHECK(result_code(out)==0 && rw::u32(out.payload+4)==id && axes[0].watchdog_feeds==1);
    arm_bench();
    rp::disconnected(0);rp::service_transports();
    CHECK(motors[0].is_armed_);
    uint8_t beat[4]{};rw::put32(beat,id);
    mock_now_ms+=999;
    CHECK(result_code(request(rw::Command::BenchHeartbeat,2,tcp,beat,4))==0);
    const auto fed=axes[0].watchdog_feeds;
    mock_now_ms+=600;
    in.command=uint16_t(rw::Command::BenchHeartbeat);in.sequence=sequence;in.length=4;
    std::memcpy(in.payload,beat,4);rp::handle_frame(2,in,out);
    CHECK(result_code(out)==0 && axes[0].watchdog_feeds==fed);
    mock_now_ms+=400;
    rp::fast_guard();
    CHECK(!motors[0].is_armed_ && (rp::latched & rehab::FaultHeartbeat));
    CHECK(rp::bench.outcome==rp::BenchEnd::Heartbeat && !rp::motor_may_arm());
    CHECK(result_code(request(rw::Command::BenchHeartbeat,2,tcp,beat,4))==uint32_t(Result::InvalidState));
    CHECK(result_code(request(rw::Command::BenchClearFaults,2,tcp))==uint32_t(Result::Busy));
    idle_native();rp::bench_update();
    CHECK(result_code(request(rw::Command::BenchClearFaults,2,tcp))==0 && !rp::latched);
    start_bench(tcp);arm_bench();
    rp::disconnected(2);
    CHECK(!motors[0].is_armed_ && rp::bench.outcome==rp::BenchEnd::Disconnect);
    rp::service_transports();
    mock_rng.DR=tcp;
    submit(2,rw::Command::Hello);
    const auto reused=replies(2);
    CHECK(reused.size()==1 && !reused[0].session && result_code(reused[0])==uint32_t(Result::Inhibited));
    idle_native();rp::bench_update();tcp=tcp_hello();
    CHECK(result_code(request(rw::Command::BenchStop,2,tcp))==0 && rp::latched);
    CHECK(result_code(request(rw::Command::BenchClearFaults,2,tcp))==0 && !rp::latched);
    const auto deadline_id=start_bench(tcp,bench_payload(5,5,1450));arm_bench();
    rw::put32(beat,deadline_id);
    mock_now_ms+=900;
    CHECK(result_code(request(rw::Command::BenchHeartbeat,2,tcp,beat,4))==0);
    mock_now_ms+=550;rp::fast_guard();
    CHECK(!motors[0].is_armed_ && rp::bench.outcome==rp::BenchEnd::Deadline);

    tcp=boot_bench();start_bench(tcp);arm_bench();
    mock_now_ms+=999;
    axes[0].error_=Axis::ERROR_WATCHDOG_TIMER_EXPIRED;
    motors[0].disarm();rp::fast_guard();
    CHECK(rp::bench.outcome==rp::BenchEnd::Heartbeat && (rp::latched & rehab::FaultHeartbeat));

    tcp=boot_bench();
    in.command=uint16_t(rw::Command::BenchStart);in.session=tcp;in.sequence=++sequence;in.length=24;
    std::memcpy(in.payload,data.data(),24);
    rp::dispatching_command=true;rp::dispatch_port=2;rp::dispatch_epoch=rp::owner_epoch;
    rp::dispatch_fault_generation=rp::fault_generation;rp::dispatch_transport_generation=rp::transport_generation[2];
    CriticalSectionContext::before_enter=[]() {
        CriticalSectionContext::before_enter=nullptr;rp::trip(rehab::FaultStop);
    };
    rp::service.handle(2,in,out,rp::now_us(),rp::feedback);
    rp::dispatching_command=false;
    CHECK(result_code(out)==uint32_t(Result::Stale) && !rp::bench_owned() && !motors[0].is_armed_);
}

static void stewart_position_group(unsigned owner) {
    const auto tcp=boot_bench();
    const unsigned observer=owner==0?2:0;
    const uint32_t owner_session=owner==0?session:tcp,observer_session=owner==0?tcp:session;
    rp::active_network_slot=owner==0?0:3;
    auto& a=axes[0];
    a.min_endstop_.config_.enabled=a.max_endstop_.config_.enabled=true;
    a.encoder_.pos_estimate_=20.0f;
    a.encoder_.vel_estimate_=0.0f;
    auto& controller=a.controller_;
    controller.config_.control_mode=Controller::CONTROL_MODE_TORQUE_CONTROL;
    controller.config_.input_mode=Controller::INPUT_MODE_TORQUE_RAMP;
    controller.config_.enable_vel_limit=false;
    const auto status_cmd=rw::Command::PlatformStatus;
    const auto prepare_cmd=rw::Command::PlatformPrepare;
    const auto enable_cmd=rw::Command::PlatformEnable;
    const auto setpoint_cmd=rw::Command::PlatformSetpoint;
    const auto stop_cmd=rw::Command::PlatformStop;
    const auto release_cmd=rw::Command::PlatformRelease;
    uint8_t prepare[32]{}, epoch[4]{}, target[20]{};
    rw::Writer writer{prepare,sizeof(prepare)};
    CHECK(writer.word(77) && writer.real(300) && writer.real(20) && writer.real(-2) &&
          writer.real(250) && writer.real(400) && writer.real(4) && writer.real(100));
    rw::put32(epoch,77);
    ++mock_rng.DR;submit(1,rw::Command::Hello);
    const auto uart=replies(1);
    CHECK(uart.size()==1 && uart[0].session);
    CHECK(result_code(request(status_cmd,1,uart[0].session))==uint32_t(Result::Unsupported));
    CHECK(result_code(request(prepare_cmd,1,uart[0].session,prepare,32))==uint32_t(Result::Unsupported));
    CHECK(result_code(request(rw::Command::BenchStatus))==0);
    CHECK(result_code(request(rw::Command::BenchStart))==uint32_t(Result::Unsupported));
    CHECK(result_code(request(prepare_cmd,owner,owner_session,prepare,32))==uint32_t(Result::Inhibited));
    a.homing_.is_homed=true;
    a.max_endstop_.active=true;
    CHECK(result_code(request(prepare_cmd,owner,owner_session,prepare,32))==uint32_t(Result::Inhibited));
    a.max_endstop_.active=false;
    a.encoder_.pos_estimate_.fresh=false;
    CHECK(result_code(request(prepare_cmd,owner,owner_session,prepare,32))==uint32_t(Result::Inhibited));
    a.encoder_.pos_estimate_.fresh=true;
    if(owner==0)CHECK(result_code(request(prepare_cmd,2,tcp,prepare,32))==uint32_t(Result::Inhibited));
    CHECK(result_code(request(prepare_cmd,owner,owner_session,prepare,32))==0);
    CHECK(rp::stewart.phase==rp::StewartPhase::Prepared && rp::stewart.port==owner && !motors[0].is_armed_);
    CHECK(result_code(request(prepare_cmd,observer,observer_session,prepare,32))==uint32_t(Result::Busy));
    CHECK(result_code(request(enable_cmd,observer,observer_session,epoch,4))==uint32_t(Result::NotOwner));
    CHECK(result_code(request(release_cmd,observer,observer_session,epoch,4))==uint32_t(Result::NotOwner));
    ++mock_rng.DR;submit(owner,rw::Command::Hello);
    const auto repeated_hello=replies(owner);
    CHECK(repeated_hello.size()==1 && result_code(repeated_hello[0])==uint32_t(Result::Busy));
    CHECK(!rehab::native_input_allowed() && !rp::motor_may_arm());
    CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));
    auto s=request(status_cmd,observer,observer_session);
    CHECK(s.length==40 && rw::u32(s.payload+4)==1 && rw::u32(s.payload+12)==1 &&
          rw::u32(s.payload+16)==77 && (rw::u32(s.payload+24)&31)==29);
    CHECK(rp::bench_real(s.payload+32)==300 && rp::bench_real(s.payload+36)==0);
    a.encoder_.vel_estimate_.fresh=false;
    CHECK(!(rw::u32(request(status_cmd,owner,owner_session).payload+24)&1));
    CHECK(result_code(request(enable_cmd,owner,owner_session,epoch,4))==uint32_t(Result::Inhibited));
    a.encoder_.vel_estimate_.fresh=true;
    CHECK(result_code(request(enable_cmd,owner,owner_session,epoch,4))==0 && controller.input_pos_==20);
    CHECK(!rp::motor_may_arm());
    a.current_state_=Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    a.requested_state_=Axis::AXIS_STATE_UNDEFINED;
    CHECK(rp::motor_may_arm());
    motors[0].is_armed_=true;
    CHECK(result_code(request(release_cmd,owner,owner_session,epoch,4))==uint32_t(Result::Busy));
    rw::Writer setpoint{target,sizeof(target)};
    CHECK(setpoint.word(77) && setpoint.word(1) && setpoint.word(mock_now_ms+20) &&
          setpoint.real(300.04f) && setpoint.real(1.0f));
    CHECK(result_code(request(setpoint_cmd,observer,observer_session,target,20))==uint32_t(Result::NotOwner));
    CHECK(result_code(request(stop_cmd,observer,observer_session,epoch,4))==uint32_t(Result::NotOwner));
    rp::disconnected(observer);rp::service_transports();
    CHECK(motors[0].is_armed_ && !rp::stewart.disconnected && !rp::latched);
    CHECK(result_code(request(setpoint_cmd,owner,owner_session,target,20))==0);
    CHECK(result_code(request(setpoint_cmd,owner,owner_session,target,20))==uint32_t(Result::Busy));
    step(19);
    CHECK(rp::stewart.applied.frame==0 && controller.input_pos_==20);
    step(1);
    CHECK(rp::stewart.applied.frame==1 && std::fabs(controller.input_pos_-19.98f)<0.0001f &&
          controller.input_vel_==-0.5f);
    CHECK(result_code(request(setpoint_cmd,owner,owner_session,target,20))==uint32_t(Result::Stale));
    CHECK(result_code(request(stop_cmd,owner,owner_session,epoch,4))==0);
    CHECK(!motors[0].is_armed_ && !rp::motor_may_arm());
    CHECK(result_code(request(release_cmd,owner,owner_session,epoch,4))==uint32_t(Result::Busy));
    idle_native();worker_once();
    CHECK(controller.config_.control_mode==Controller::CONTROL_MODE_TORQUE_CONTROL &&
          controller.config_.input_mode==Controller::INPUT_MODE_TORQUE_RAMP &&
          !controller.config_.enable_vel_limit && !a.config_.enable_watchdog);
    CHECK(result_code(request(release_cmd,owner,owner_session,epoch,4))==0 && rehab::native_input_allowed());
    CHECK(!(rw::u32(request(status_cmd,owner,owner_session).payload+24)&1));

    mock_now_ms=UINT32_MAX-12;
    CHECK(result_code(request(prepare_cmd,owner,owner_session,prepare,32))==0);
    CHECK(result_code(request(enable_cmd,owner,owner_session,epoch,4))==0);
    a.current_state_=Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    a.requested_state_=Axis::AXIS_STATE_UNDEFINED;
    motors[0].is_armed_=true;
    rw::put32(target+8,mock_now_ms+20);
    CHECK(result_code(request(setpoint_cmd,owner,owner_session,target,20))==0);
    step(20);CHECK(rp::stewart.applied.frame==1);
    step(199);CHECK(motors[0].is_armed_);
    if(owner==0) {
        rp::disconnected(owner);
        CHECK(!motors[0].is_armed_ && (rp::latched&rehab::FaultHeartbeat) && rp::stewart.disconnected);
        rp::service_transports();
        mock_rng.DR=owner_session;submit(owner,rw::Command::Hello);
        const auto reused=replies(owner);
        CHECK(reused.size()==1 && !reused[0].session && result_code(reused[0])==uint32_t(Result::Inhibited));
    } else {
        step(1);CHECK(!motors[0].is_armed_ && (rp::latched&rehab::FaultTargetExpired));
        rp::disconnected(owner);
    }
    idle_native();worker_once();
    CHECK(!rp::stewart_owned() && !a.config_.enable_watchdog);
}

static void stewart_host_loss(unsigned owner,bool watchdog) {
    const auto tcp=boot_bench();
    const uint32_t lease=owner==0?session:tcp;
    rp::active_network_slot=owner==0?0:3;
    auto& a=axes[0];
    a.min_endstop_.config_.enabled=a.max_endstop_.config_.enabled=true;
    a.homing_.is_homed=true;
    a.encoder_.pos_estimate_=20.0f;
    a.encoder_.vel_estimate_=0.0f;
    mock_now_ms=UINT32_MAX-230;
    uint8_t prepare[32]{},epoch[4]{};
    rw::Writer writer{prepare,sizeof(prepare)};
    CHECK(writer.word(79) && writer.real(300) && writer.real(20) && writer.real(-2) &&
          writer.real(250) && writer.real(400) && writer.real(4) && writer.real(100));
    rw::put32(epoch,79);
    CHECK(result_code(request(rw::Command::PlatformPrepare,owner,lease,prepare,32))==0);
    CHECK(result_code(request(rw::Command::PlatformEnable,owner,lease,epoch,4))==0);
    a.current_state_=Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    a.requested_state_=Axis::AXIS_STATE_UNDEFINED;
    motors[0].is_armed_=true;
    if(watchdog) {
        step(rp::stewart_watchdog_ms-1);CHECK(motors[0].is_armed_);
        step(1);
        CHECK(rp::stewart.phase==rp::StewartPhase::Fault && (rp::latched&rehab::FaultTargetExpired));
    } else {
        CHECK(result_code(request(rw::Command::PlatformStop,owner,lease,epoch,4))==0);
        CHECK(rp::stewart.phase==rp::StewartPhase::Stopping && !rp::latched);
    }
    CHECK(!motors[0].is_armed_ && !rp::stewart.disconnected && rp::stewart_owned());
    const auto stopped_ms=mock_now_ms;
    mock_now_ms=stopped_ms+rp::stewart_prepare_ms-1;
    if(watchdog)idle_native();
    worker_once();
    CHECK(rp::stewart_owned());
    ++mock_rng.DR;submit(owner,rw::Command::Hello);
    const auto early=replies(owner);
    CHECK(early.size()==1 && result_code(early[0])==uint32_t(Result::Busy));
    mock_now_ms=stopped_ms+rp::stewart_prepare_ms;
    if(!watchdog) {
        worker_once();CHECK(rp::stewart_owned()); // Expiry also requires quiescence.
        idle_native();
    }
    worker_once();
    if(owner==2) {
        CHECK(rp::stewart_owned());
        CHECK(result_code(request(rw::Command::PlatformRelease,owner,lease,epoch,4))==0);
    } else {
        CHECK(!rp::stewart_owned() && !a.config_.enable_watchdog);
        ++mock_rng.DR;submit(owner,rw::Command::Hello);
        const auto recovered=replies(owner);
        CHECK(recovered.size()==1 && result_code(recovered[0])==0 && recovered[0].session!=lease);
        if(watchdog) {
            CHECK(rp::latched&rehab::FaultTargetExpired);
            CHECK(result_code(request(rw::Command::PlatformPrepare,owner,recovered[0].session,prepare,32))==
                  uint32_t(Result::Inhibited));
        }
    }
}

static std::array<uint8_t,28> open_payload(uint32_t epoch,float distance=-25,float velocity=-20,
                                          uint32_t duration=3000) {
    std::array<uint8_t,28> payload{};
    rw::Writer w{payload.data(),payload.size()};
    w.word(epoch);w.real(distance);w.real(velocity);w.real(distance==0?0:10);
    w.real(distance==0?0:2);w.real(distance==0?0:1);w.word(duration);
    return payload;
}

static uint32_t open_word(rw::Command cmd,uint32_t epoch,uint32_t due=0,
                          unsigned port=0,uint32_t lease=0) {
    uint8_t data[8]{};
    rw::put32(data,epoch);rw::put32(data+4,due);
    return result_code(request(cmd,port,lease,data,cmd==rw::Command::OpenStartAt?8:4));
}

static void open_prepare(uint32_t epoch,float distance=-25,float velocity=-20,uint32_t duration=3000) {
    const auto data=open_payload(epoch,distance,velocity,duration);
    CHECK(result_code(request(rw::Command::OpenPrepare,0,0,data.data(),data.size()))==0);
}

static void open_schedule(uint32_t epoch,bool heartbeat=true) {
    CHECK(open_word(rw::Command::OpenStartAt,epoch,mock_now_ms+100)==0);
    if(heartbeat)CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==0);
    mock_now_ms+=99;rp::usb_open_update();
    CHECK(!motors[0].is_armed_ && axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED);
    ++mock_now_ms;rp::usb_open_update();
}

static void usb_open_run_and_stop() {
    const auto tcp=boot_bench();
    auto& a=axes[0];
    a.config_.general_lockin.current=.7f;a.config_.watchdog_timeout=2.5f;
    const uint32_t epoch=717;
    CHECK(result_code(request(rw::Command::OpenStatus,2,tcp))==0);
    auto status=request(rw::Command::OpenStatus);
    CHECK(status.length==48 && rw::u32(status.payload+4)==1 && rw::u32(status.payload+28)==6);
    const auto bad=open_payload(epoch,-25,20);
    CHECK(result_code(request(rw::Command::OpenPrepare,0,0,bad.data(),bad.size()))==uint32_t(Result::InvalidConfig));
    open_prepare(epoch);
    CHECK(rp::usb_open_owned() && a.config_.general_lockin.current==.7f && !a.config_.enable_watchdog);
    CHECK(!rehab::native_input_allowed() && !rp::axis_request_allowed(Axis::AXIS_STATE_LOCKIN_SPIN));
    CHECK(result_code(request(rw::Command::Acquire))==uint32_t(Result::Busy));
    const auto tcp_start=bench_payload();
    CHECK(result_code(request(rw::Command::BenchStart,2,tcp,tcp_start.data(),tcp_start.size()))==uint32_t(Result::Busy));
    CHECK(open_word(rw::Command::OpenStartAt,epoch,mock_now_ms+29)==uint32_t(Result::InvalidConfig));
    CHECK(open_word(rw::Command::OpenStartAt,epoch+1,mock_now_ms+100)==uint32_t(Result::NotOwner));
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==uint32_t(Result::InvalidState));
    mock_now_ms=0xffffffd0u;rp::usb_open.prepared_ms=mock_now_ms;
    open_schedule(epoch);
    CHECK(a.config_.general_lockin.finish_distance==-25 && a.config_.enable_watchdog && a.config_.watchdog_timeout==.2f);
    arm_bench();
    a.open_loop_controller_.total_distance_=-11.1f;
    status=request(rw::Command::OpenStatus);
    CHECK(rw::u32(status.payload+12)==epoch && rw::u32(status.payload+16)==3 && rw::u32(status.payload+20)==mock_now_ms);
    CHECK(rw::u32(status.payload+24)==uint32_t(Axis::AXIS_STATE_LOCKIN_SPIN) && rw::u32(status.payload+28)==1);
    CHECK(rp::bench_real(status.payload+40)==-25 && rp::bench_real(status.payload+44)==-11.1f);
    const auto count=a.watchdog_feeds;
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==0 && a.watchdog_feeds==count+1);
    rp::disconnected(2);rp::service_transports();CHECK(motors[0].is_armed_);
    a.open_loop_controller_.total_distance_=-25;
    idle_native();rp::usb_open_update();
    CHECK(!rp::usb_open_owned() && !a.config_.enable_watchdog && a.config_.watchdog_timeout==2.5f);
    CHECK(a.config_.general_lockin.current==.7f && rp::usb_open.outcome==rp::BenchEnd::Complete);
    status=request(rw::Command::OpenStatus);
    CHECK(rw::u32(status.payload+16)==4 && rw::u32(status.payload+36)==1 && rp::bench_real(status.payload+44)==-25);
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==0 && open_word(rw::Command::OpenStop,epoch)==0);

    open_prepare(epoch+1,0,0);open_schedule(epoch+1);
    CHECK(rp::usb_open.phase==rp::UsbOpenPhase::Complete && !rp::usb_open_owned() && !motors[0].is_armed_);
    CHECK(a.requested_state_==Axis::AXIS_STATE_UNDEFINED && a.config_.general_lockin.current==.7f);
    open_prepare(epoch+2);open_schedule(epoch+2);arm_bench();
    a.open_loop_controller_.total_distance_=-6;
    CHECK(open_word(rw::Command::OpenStop,epoch+2)==0);
    CHECK(!motors[0].is_armed_ && rp::usb_open.phase==rp::UsbOpenPhase::Stopped && rp::usb_open.travelled==-6);
    idle_native();rp::usb_open_update();CHECK(!rp::usb_open_owned());
}

static void tcp_open_ownership() {
    const auto tcp=boot_bench();
    constexpr unsigned port=2;
    constexpr uint32_t epoch=718;
    const auto data=open_payload(epoch);
    rp::active_network_slot=0;
    CHECK(result_code(request(rw::Command::OpenPrepare,port,tcp,data.data(),data.size()))==
          uint32_t(Result::Inhibited));
    rp::active_network_slot=6;
    CHECK(result_code(request(rw::Command::OpenPrepare,port,tcp,data.data(),data.size()))==0);
    CHECK(rp::usb_open_owned() && rp::usb_open.port==port &&
          rp::usb_open.phase==rp::UsbOpenPhase::Prepared && !rehab::native_input_allowed());

    CHECK(result_code(request(rw::Command::OpenPrepare,0,0,data.data(),data.size()))==
          uint32_t(Result::Busy));
    const auto tcp_start=bench_payload();
    CHECK(result_code(request(rw::Command::BenchStart,port,tcp,tcp_start.data(),tcp_start.size()))==
          uint32_t(Result::Busy));
    CHECK(open_word(rw::Command::OpenStartAt,epoch+1,mock_now_ms+100,port,tcp)==uint32_t(Result::NotOwner));
    CHECK(open_word(rw::Command::OpenStartAt,epoch,mock_now_ms+100,port,session)==uint32_t(Result::BadSequence));
    CHECK(open_word(rw::Command::OpenStartAt,epoch,mock_now_ms+100)==uint32_t(Result::NotOwner));
    ++mock_rng.DR;submit(port,rw::Command::Hello);
    auto out=replies(port);
    CHECK(out.size()==1 && result_code(out[0])==uint32_t(Result::Busy));

    const auto due=mock_now_ms+100;
    CHECK(open_word(rw::Command::OpenStartAt,epoch,due,port,tcp)==0);
    CHECK(rp::usb_open.phase==rp::UsbOpenPhase::Scheduled);
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==uint32_t(Result::NotOwner));
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch,0,port,tcp)==0);
    mock_now_ms=due-1;rp::usb_open_update();
    CHECK(axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED && !motors[0].is_armed_);
    mock_now_ms=due;rp::usb_open_update();arm_bench();
    CHECK(rp::usb_open.phase==rp::UsbOpenPhase::Active);
    CHECK(open_word(rw::Command::OpenStop,epoch)==uint32_t(Result::NotOwner));
    CHECK(motors[0].is_armed_);
    const auto status=request(rw::Command::OpenStatus);
    CHECK(result_code(status)==0 && rw::u32(status.payload+12)==epoch && rw::u32(status.payload+28)==1);

    rp::disconnected(0);rp::service_transports();
    CHECK(motors[0].is_armed_);
    CHECK(open_word(rw::Command::OpenStop,epoch,0,port,tcp)==0);
    CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Stopped);
    idle_native();rp::usb_open_update();
    CHECK(!rp::usb_open_owned() && rehab::native_input_allowed());
}

static void tcp_open_disconnect() {
    constexpr unsigned port=2;
    constexpr uint32_t epoch=719;
    const auto data=open_payload(epoch);
    for (const bool disconnect : {true,false}) {
        const auto tcp=boot_bench();rp::active_network_slot=1;
        CHECK(result_code(request(rw::Command::OpenPrepare,port,tcp,data.data(),data.size()))==0);
        const auto due=mock_now_ms+100;
        CHECK(open_word(rw::Command::OpenStartAt,epoch,due,port,tcp)==0);
        CHECK(open_word(rw::Command::OpenHeartbeat,epoch,0,port,tcp)==0);
        mock_now_ms=due;rp::usb_open_update();arm_bench();
        if(disconnect) {
            rp::disconnected(port);
            CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Disconnect);
            rp::service_transports();
            mock_rng.DR=tcp;submit(port,rw::Command::Hello);
            const auto stale=replies(port);
            CHECK(stale.size()==1 && result_code(stale[0])==uint32_t(Result::Inhibited));
        } else {
            mock_now_ms=rp::usb_open.heartbeat_ms+199;
            rp::fast_guard();CHECK(motors[0].is_armed_);
            ++mock_now_ms;rp::fast_guard();
            CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Heartbeat);
        }
        idle_native();rp::usb_open_update();
        CHECK(!rp::usb_open_owned() && (rp::latched&rehab::FaultHeartbeat));
        if(disconnect) {
            const auto fresh=tcp_hello();
            CHECK(fresh!=tcp);
            CHECK(open_word(rw::Command::OpenHeartbeat,epoch,0,port,fresh)==uint32_t(Result::NotOwner));
            CHECK(result_code(request(rw::Command::BenchClearFaults,port,fresh))==0 && !rp::latched);
            CHECK(!rp::usb_open_owned() && axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED);
        }
    }
}

static void usb_open_expiries() {
    constexpr uint32_t epoch=240;
    boot_bench();open_prepare(epoch);open_schedule(epoch,false);
    CHECK(!motors[0].is_armed_ && rp::usb_open.phase==rp::UsbOpenPhase::Fault);
    CHECK((rp::latched&rehab::FaultHeartbeat) && axes[0].requested_state_!=Axis::AXIS_STATE_LOCKIN_SPIN);

    boot_bench();mock_now_ms=0xfffffff0u;open_prepare(epoch);
    const uint32_t wrapped_due=mock_now_ms+100;
    CHECK(open_word(rw::Command::OpenStartAt,epoch,wrapped_due)==0);
    mock_now_ms=wrapped_due-19;
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==uint32_t(Result::Stale));
    mock_now_ms=wrapped_due+1;
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==uint32_t(Result::Stale));
    rp::usb_open_update();
    CHECK(rp::usb_open.outcome==rp::BenchEnd::Heartbeat && !motors[0].is_armed_);

    boot_bench();open_prepare(epoch);
    const uint32_t due=mock_now_ms+100;
    CHECK(open_word(rw::Command::OpenStartAt,epoch,due)==0);
    mock_now_ms=due-20;CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==0);
    mock_now_ms=due-1;CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==0);
    mock_now_ms=due;rp::usb_open_update();
    CHECK(axes[0].requested_state_==Axis::AXIS_STATE_LOCKIN_SPIN && rp::usb_open.phase==rp::UsbOpenPhase::Active);

    boot_bench();open_prepare(epoch);open_schedule(epoch);arm_bench();
    mock_now_ms=rp::usb_open.heartbeat_ms+199;
    rp::fast_guard();CHECK(motors[0].is_armed_);
    ++mock_now_ms;rp::fast_guard();
    CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Heartbeat);
    idle_native();rp::usb_open_update();CHECK(!rp::usb_open_owned());

    boot_bench();open_prepare(epoch);open_schedule(epoch);arm_bench();
    rp::disconnected(0);
    CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Disconnect);
    idle_native();rp::usb_open_update();rp::service_transports();CHECK(!rp::usb_open_owned());
    ++mock_rng.DR;submit(0,rw::Command::Hello);const auto next=replies(0);
    CHECK(next.size()==1 && next[0].session!=session);
    session=next[0].session;
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==uint32_t(Result::NotOwner));
    CHECK(axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED);

    boot_bench();open_prepare(epoch);open_schedule(epoch);arm_bench();
    for(unsigned i=0;i<59;++i){mock_now_ms+=50;CHECK(open_word(rw::Command::OpenHeartbeat,epoch)==0);}
    mock_now_ms+=49;rp::fast_guard();CHECK(motors[0].is_armed_);
    ++mock_now_ms;rp::fast_guard();
    CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Deadline);

    boot_bench();open_prepare(epoch);
    mock_now_ms+=2000;rp::usb_open_update();
    CHECK(!rp::usb_open_owned() && rp::usb_open.outcome==rp::BenchEnd::Deadline && !rp::latched);
    CHECK(open_word(rw::Command::OpenStartAt,epoch,mock_now_ms+100)==uint32_t(Result::InvalidState));
}


static uint32_t continuous_target(uint32_t epoch,uint32_t seq,uint32_t at,float value,
                                  unsigned port=0,uint32_t connection=0,uint32_t ttl=160) {
    uint8_t payload[20]{};
    rw::Writer writer{payload,sizeof(payload)};
    writer.word(epoch);writer.word(seq);writer.word(at);writer.word(ttl);writer.real(value);
    return result_code(request(rw::Command::OpenContinuousVelocity,port,connection,payload,sizeof(payload)));
}

static uint32_t continuous_prepare(uint32_t epoch,float speed,unsigned port=0,uint32_t connection=0,
                                   uint32_t duration=1300) {
    uint8_t payload[28]{};
    rw::Writer writer{payload,sizeof(payload)};
    writer.word(epoch);writer.real(10);writer.real(speed);writer.real(10);writer.real(2);writer.real(.02f);
    writer.word(duration);
    return result_code(request(rw::Command::OpenContinuousPrepare,port,connection,payload,sizeof(payload)));
}

static uint32_t continuous_start(uint32_t epoch,unsigned port=0,uint32_t connection=0,
                                 uint32_t duration=1300,bool queue=true) {
    CHECK(continuous_prepare(epoch,10.f,port,connection,duration)==0);
    const auto due=mock_now_ms+100;
    CHECK(open_word(rw::Command::OpenStartAt,epoch,due,port,connection)==0);
    if(queue)CHECK(continuous_target(epoch,1,due,6,port,connection)==0);
    mock_now_ms=due-1;rp::usb_open_update();
    CHECK(!motors[0].is_armed_ && axes[0].requested_state_==Axis::AXIS_STATE_UNDEFINED);
    mock_now_ms=due;rp::usb_open_update();
    return due;
}

static void continuous_one_ramp_reverse_and_ttl() {
    constexpr uint32_t epoch=812;
    const auto tcp=boot_bench();
    rp::active_network_slot=4;
    mock_now_ms=0xfffffff0u; // cross the 32-bit clock wrap on the first frame
    const auto due=continuous_start(epoch,2,tcp);
    auto& axis=axes[0];
    auto& loop=axis.open_loop_controller_;
    loop.target_vel_=0;
    arm_bench();
    CHECK(axis.config_.enable_watchdog && axis.config_.watchdog_timeout==.3f);
    CHECK(axis.config_.general_lockin.vel==0 && !axis.config_.general_lockin.finish_on_distance);
    CHECK(loop.target_vel_==0 && rp::usb_open.stream.applied==1);
    mock_now_ms=due+21;rp::fast_guard();
    CHECK(loop.target_vel_==6 && motors[0].is_armed_);
    CHECK(open_word(rw::Command::OpenHeartbeat,epoch,0,2,tcp)==uint32_t(Result::InvalidState));
    CHECK(continuous_target(epoch,2,due+90,-4)==uint32_t(Result::NotOwner));
    CHECK(continuous_target(epoch+1,2,due+90,-4,2,tcp)==uint32_t(Result::NotOwner));
    CHECK(continuous_target(epoch,2,due+90,11,2,tcp)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,2,due+90,NAN,2,tcp)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,2,due+90,-4,2,tcp,261)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,2,mock_now_ms+9,-4,2,tcp)==uint32_t(Result::Stale));
    const auto feed=axis.watchdog_feeds;
    CHECK(continuous_target(epoch,2,due+90,-4,2,tcp)==0);
    CHECK(continuous_target(epoch,3,due+100,1,2,tcp)==uint32_t(Result::Stale));
    mock_now_ms=due+89;rp::fast_guard();
    CHECK(axis.watchdog_feeds==feed && loop.target_vel_==6);
    loop.phase_vel_=2.f;
    mock_now_ms=due+90;rp::fast_guard();
    CHECK(axis.watchdog_feeds==feed+1 && loop.target_vel_==0 && motors[0].is_armed_);
    loop.phase_vel_=0.f;
    ++mock_now_ms;rp::fast_guard();
    CHECK(loop.target_vel_==-4 && axis.requested_state_==Axis::AXIS_STATE_UNDEFINED);
    CHECK(continuous_target(epoch,1,due+130,1,2,tcp)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,2,due+130,1,2,tcp)==uint32_t(Result::Stale));
    auto status=request(rw::Command::OpenContinuousStatus,2,tcp);
    CHECK(status.length==108 && rw::u32(status.payload+48)==2 && rw::u32(status.payload+52)==epoch);
    CHECK(rw::u32(status.payload+56)==2 && rw::u32(status.payload+60)==2);
    CHECK(rw::u32(status.payload+64)==due+90 && rp::bench_real(status.payload+68)==-4.f);
    CHECK(rw::u32(status.payload+80)==0 && rw::u32(status.payload+84)==300000);
    CHECK(rp::bench_real(status.payload+88)==100.f && rp::bench_real(status.payload+92)==100.f);
    CHECK(rp::bench_real(status.payload+96)==3000.f && rp::bench_real(status.payload+100)==.01f);
    CHECK(rp::bench_real(status.payload+104)==2.f);
    CHECK(continuous_target(epoch,3,due+250,1,2,tcp)==uint32_t(Result::Stale));
    mock_now_ms=due+249;rp::fast_guard();CHECK(motors[0].is_armed_);
    ++mock_now_ms;rp::fast_guard();CHECK(!motors[0].is_armed_ && (rp::latched&rehab::FaultHeartbeat));
    idle_native();rp::usb_open_update();CHECK(!rp::usb_open_owned() && !axis.config_.enable_watchdog);
}

static void continuous_missing_first_and_stop_priority() {
    constexpr uint32_t epoch=813;
    boot_bench();
    continuous_start(epoch,0,0,1300,false);
    CHECK(!motors[0].is_armed_ && rp::usb_open.phase==rp::UsbOpenPhase::Fault);
    CHECK(rp::latched&rehab::FaultHeartbeat);
    boot_bench();
    const auto due=continuous_start(epoch);
    arm_bench();
    CHECK(continuous_target(epoch,2,due+90,-4)==0);
    CHECK(open_word(rw::Command::OpenStop,epoch)==0 && !motors[0].is_armed_);
    CHECK(continuous_target(epoch,3,due+100,4)==uint32_t(Result::InvalidState));
    mock_now_ms=due+90;rp::fast_guard();
    CHECK(rp::usb_open.stream.applied==1 && !motors[0].is_armed_);
    idle_native();rp::usb_open_update();
    CHECK(!rp::usb_open_owned() && rp::usb_open.outcome==rp::BenchEnd::Stopped);
}

static void continuous_speed_limits() {
    constexpr uint32_t epoch=815;
    boot_bench();
    CHECK(continuous_prepare(epoch,100.01f)==uint32_t(Result::InvalidConfig));
    CHECK(!rp::usb_open_owned() && !motors[0].is_armed_);
    CHECK(continuous_prepare(epoch,100.f)==0);
    const auto due=mock_now_ms+100;
    CHECK(open_word(rw::Command::OpenStartAt,epoch,due)==0);
    CHECK(continuous_target(epoch,1,due,100.01f)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,1,due,-100.01f)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,1,due,100.f)==0);
    mock_now_ms=due;rp::usb_open_update();arm_bench();
    auto& loop=axes[0].open_loop_controller_;
    mock_now_ms=due+21;rp::fast_guard();
    CHECK(loop.target_vel_==100.f && motors[0].is_armed_);
    CHECK(continuous_target(epoch,2,due+90,-100.f)==0);
    loop.phase_vel_=1.f;
    mock_now_ms=due+90;rp::fast_guard();
    CHECK(loop.target_vel_==0.f && motors[0].is_armed_);
    loop.phase_vel_=0.f;
    ++mock_now_ms;rp::fast_guard();
    CHECK(loop.target_vel_==-100.f && motors[0].is_armed_);
    CHECK(open_word(rw::Command::OpenStop,epoch)==0 && !motors[0].is_armed_);

    boot_bench();
    CHECK(continuous_prepare(epoch,30.f)==0);
    const auto lower_due=mock_now_ms+100;
    CHECK(open_word(rw::Command::OpenStartAt,epoch,lower_due)==0);
    CHECK(continuous_target(epoch,1,lower_due,100.f)==uint32_t(Result::Stale));
    CHECK(continuous_target(epoch,1,lower_due,30.f)==0);
}

static void continuous_budgets_and_disconnect() {
    constexpr uint32_t epoch=814;
    boot_bench();continuous_start(epoch);arm_bench();
    auto& loop=axes[0].open_loop_controller_;
    loop.phase_=1.25f;
    loop.total_distance_=6.f;rp::fast_guard();CHECK(motors[0].is_armed_);
    loop.total_distance_=1.f;rp::fast_guard();
    CHECK(!motors[0].is_armed_ && axes[0].requested_state_==Axis::AXIS_STATE_IDLE);
    CHECK(!rp::latched && rp::usb_open.phase==rp::UsbOpenPhase::Complete &&
          rp::usb_open.outcome==rp::BenchEnd::Complete &&
          rp::usb_open.stream.stop_reason==rp::ContStopReason::PathBudget &&
          rp::usb_open.stream.path==11.f);
    idle_native();rp::usb_open_update();
    CHECK(!rp::usb_open_owned() && axes[0].open_loop_controller_.initial_phase_==0.f);

    const auto due=continuous_start(epoch+1);
    CHECK(axes[0].open_loop_controller_.initial_phase_==1.25f);
    loop.phase_=0.f;
    arm_bench();
    CHECK(loop.phase_.any().value_or(0.f)==1.25f);
    mock_now_ms=due+1200;
    rp::usb_open.heartbeat_ms=mock_now_ms; // isolate duration from the independently tested command TTL
    rp::usb_open.stream.expiry=due+1500;
    rp::fast_guard();CHECK(motors[0].is_armed_);
    mock_now_ms=due+1300;rp::fast_guard();
    CHECK(!motors[0].is_armed_ && axes[0].requested_state_==Axis::AXIS_STATE_IDLE);
    CHECK(!rp::latched && rp::usb_open.phase==rp::UsbOpenPhase::Complete &&
          rp::usb_open.outcome==rp::BenchEnd::Complete &&
          rp::usb_open.stream.stop_reason==rp::ContStopReason::Duration);
    idle_native();rp::usb_open_update();CHECK(!rp::usb_open_owned());

    boot_bench();continuous_start(epoch);arm_bench();
    rp::disconnected(0);CHECK(!motors[0].is_armed_ && rp::usb_open.outcome==rp::BenchEnd::Disconnect);
    CHECK((rp::latched&rehab::FaultHeartbeat) && rp::usb_open.stream.stop_reason==rp::ContStopReason::Heartbeat);
    idle_native();rp::usb_open_update();rp::service_transports();
    ++mock_rng.DR;submit(0,rw::Command::Hello);auto hello=replies(0);CHECK(hello.size()==1);session=hello[0].session;
    CHECK(result_code(request(rw::Command::BenchStatus,0))==0);
    CHECK(result_code(request(rw::Command::BenchClearFaults,0))==0 && !rp::latched);
    CHECK(result_code(request(rw::Command::BenchStart,0))==uint32_t(Result::Unsupported));
}

int main(){try{
    test_preserve_parameters_and_boot();test_network_slot_and_identity();native_isolation();admission_and_exit();faults_and_sessions();old_generation();mutation_race_and_replay();observers_and_deadlines();
    bench_start_finish_and_stop();bench_expiry_and_races();
    stewart_position_group(2);stewart_position_group(0);
    stewart_host_loss(0,true);stewart_host_loss(0,false);stewart_host_loss(2,false);
    usb_open_run_and_stop();usb_open_expiries();tcp_open_ownership();tcp_open_disconnect();
    continuous_one_ramp_reverse_and_ttl();continuous_missing_first_and_stop_priority();
    continuous_budgets_and_disconnect();continuous_speed_limits();
    std::printf("PASS: %u V1.3 training/native integration checks\n",checks);
}catch(const TestFailure&){return 1;}return 0;}
