#include "Simulation.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>

// ==================== Simulation 클래스 ====================

Simulation::Simulation(const SimulationConfig& config)
    : config(config),
      current_mode(config.initial_mode),
      accumulator(0.0),
      last_frame_time(0.0),
      frame_count(0),
      fps_timer(0.0),
      mouse_position(0, 0),
      mouse_dragging(false),
      drag_start(0, 0)
{
    particles = std::make_unique<ParticleCollection>();
    physics_engine = std::make_unique<PhysicsEngine>();
    fluid_simulator = std::make_unique<FluidSimulator>();
    
    // 물리 엔진 설정
    PhysicsSettings settings;
    settings.boundary = Rectangle(
        config.window_width / 2.0,
        config.window_height / 2.0,
        config.window_width,
        config.window_height
    );
    settings.gravity = Vec2(0, 98.0);
    settings.enable_collisions = true;
    settings.enable_boundary_collision = true;
    physics_engine->setSettings(settings);
}

Simulation::~Simulation() {
    cleanup();
}

bool Simulation::initialize() {
    std::cout << "Initializing particle simulation...\n";
    std::cout << "Window size: " << config.window_width << "x" << config.window_height << "\n";
    std::cout << "Target FPS: " << config.target_fps << "\n";
    
    // 초기 입자 생성
    createInitialParticles();
    
    // 초기 모드 설정
    setupMode(current_mode);
    
    std::cout << "Simulation initialized with " << particles->size() << " particles\n";
    return true;
}

void Simulation::cleanup() {
    particles->clear();
    active_forces.clear();
    emitters.clear();
}

// Simulation.cpp의 run() 함수를 이것으로 교체하세요

void Simulation::run() {
    std::cout << "Starting ASCII visualization...\n";
    std::cout << "Controls:\n";
    std::cout << "  Press Ctrl+C to quit\n\n";
    
    auto last_time = std::chrono::high_resolution_clock::now();
    const double fixed_dt = 1.0 / config.target_fps;
    
    // ASCII 그리드 설정
    const int grid_width = 80;
    const int grid_height = 30;
    std::vector<std::string> grid(grid_height, std::string(grid_width, ' '));
    
    for (int frame = 0; frame < 10000; ++frame) {
        auto current_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> elapsed = current_time - last_time;
        double dt = elapsed.count();
        last_time = current_time;
        
        // 업데이트
        if (!config.paused) {
            update(dt * config.time_scale);
        }
        
        // 화면 지우기 (ANSI escape code)
        std::cout << "\033[2J\033[H";
        
        // 그리드 초기화
        for (auto& row : grid) {
            std::fill(row.begin(), row.end(), ' ');
        }
        
        // 입자를 그리드에 그리기
        for (const auto& p : particles->getParticles()) {
            if (!p.isAlive()) continue;
            
            Vec2 pos = p.getPosition();
            int x = static_cast<int>((pos.x / config.window_width) * grid_width);
            int y = static_cast<int>((pos.y / config.window_height) * grid_height);
            
            if (x >= 0 && x < grid_width && y >= 0 && y < grid_height) {
                // 속도에 따라 다른 문자 사용
                double speed = p.getVelocity().length();
                char symbol;
                if (speed < 50) symbol = '·';
                else if (speed < 150) symbol = 'o';
                else if (speed < 300) symbol = 'O';
                else symbol = '@';
                
                grid[y][x] = symbol;
            }
        }
        
        // 상단 테두리
        std::cout << "╔";
        for (int i = 0; i < grid_width; ++i) std::cout << "═";
        std::cout << "╗\n";
        
        // 그리드 출력
        for (const auto& row : grid) {
            std::cout << "║" << row << "║\n";
        }
        
        // 하단 테두리
        std::cout << "╚";
        for (int i = 0; i < grid_width; ++i) std::cout << "═";
        std::cout << "╝\n";
        
        // 통계 출력
        std::cout << "Particles: " << stats.alive_count << " | ";
        std::cout << "FPS: " << static_cast<int>(stats.fps) << " | ";
        std::cout << "Energy: " << static_cast<int>(stats.total_energy) << " | ";
        std::cout << "Collisions: " << stats.collision_count << " | ";
        
        // 모드 출력
        std::cout << "Mode: ";
        switch (current_mode) {
            case SimulationMode::GRAVITY: std::cout << "GRAVITY"; break;
            case SimulationMode::ATTRACTION: std::cout << "ATTRACTION"; break;
            case SimulationMode::REPULSION: std::cout << "REPULSION"; break;
            case SimulationMode::VORTEX: std::cout << "VORTEX"; break;
            case SimulationMode::FLUID: std::cout << "FLUID"; break;
            case SimulationMode::ELECTRO: std::cout << "ELECTRO"; break;
            default: std::cout << "SANDBOX"; break;
        }
        std::cout << "\n";
        
        // 범례
        std::cout << "Legend: · slow | o medium | O fast | @ very fast\n";
        
        // FPS 제한
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(1000.0 / config.target_fps))
        );
    }
    
    std::cout << "\nSimulation complete!\n";
}

void Simulation::update(double dt) {
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // 이미터 업데이트
    for (auto& emitter : emitters) {
        if (emitter->isActive()) {
            emitter->update(dt, *particles);
        }
    }
    
    // 물리 업데이트
    updatePhysics(dt);
    
    // 유체 시뮬레이션 (유체 모드일 때)
    if (current_mode == SimulationMode::FLUID) {
        fluid_simulator->update(*particles, dt);
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end_time - start_time;
    
    // 통계 업데이트
    updateStats(dt);
    stats.physics_time = elapsed.count();
}

void Simulation::updatePhysics(double dt) {
    physics_engine->update(*particles, dt);
    stats.collision_count = physics_engine->getCollisionCount();
}

void Simulation::updateStats(double dt) {
    stats.particle_count = particles->size();
    stats.alive_count = particles->countAlive();
    stats.total_energy = physics_engine->getTotalEnergy(*particles);
    stats.center_of_mass = particles->getCenterOfMass();
    
    // FPS 계산
    frame_count++;
    fps_timer += dt;
    if (fps_timer >= 1.0) {
        stats.fps = frame_count / fps_timer;
        frame_count = 0;
        fps_timer = 0.0;
    }
}

void Simulation::setMode(SimulationMode mode) {
    current_mode = mode;
    setupMode(mode);
}

void Simulation::setupMode(SimulationMode mode) {
    // 기존 힘 제거
    physics_engine->clearForces();
    active_forces.clear();
    
    switch (mode) {
        case SimulationMode::GRAVITY:
            SimulationPresets::setupGravityMode(*physics_engine, *particles);
            break;
            
        case SimulationMode::ATTRACTION:
            SimulationPresets::setupAttractionMode(*physics_engine, *particles);
            break;
            
        case SimulationMode::REPULSION:
            SimulationPresets::setupRepulsionMode(*physics_engine, *particles);
            break;
            
        case SimulationMode::VORTEX: {
            Vec2 center(config.window_width / 2.0, config.window_height / 2.0);
            SimulationPresets::setupVortexMode(*physics_engine, *particles, center);
            break;
        }
        
        case SimulationMode::FLUID:
            SimulationPresets::setupFluidMode(*physics_engine, *particles);
            break;
            
        case SimulationMode::ELECTRO:
            SimulationPresets::setupElectroMode(*physics_engine, *particles);
            break;
            
        case SimulationMode::SANDBOX:
            // 샌드박스 모드는 힘 없음
            break;
    }
}

void Simulation::addParticles(int count, const Vec2& position) {
    particles->createParticles(count, position, 50.0);
}

void Simulation::clearParticles() {
    particles->clear();
}

void Simulation::resetSimulation() {
    clearParticles();
    createInitialParticles();
    setupMode(current_mode);
}

void Simulation::createInitialParticles() {
    Vec2 center(config.window_width / 2.0, config.window_height / 2.0);
    
    switch (current_mode) {
        case SimulationMode::GRAVITY:
            particles->createParticles(config.initial_particle_count, center, 200.0);
            break;
            
        case SimulationMode::ATTRACTION:
        case SimulationMode::REPULSION:
            SimulationPresets::createGalaxy(*particles, center, config.initial_particle_count);
            break;
            
        case SimulationMode::VORTEX:
            SimulationPresets::createCircle(*particles, center, 150.0, config.initial_particle_count);
            break;
            
        case SimulationMode::FLUID:
            particles->createGrid(20, 25, Vec2(100, 100), 10.0);
            break;
            
        case SimulationMode::ELECTRO:
            for (int i = 0; i < config.initial_particle_count; ++i) {
                Vec2 pos = center + Vec2(
                    (rand() % 400) - 200,
                    (rand() % 400) - 200
                );
                Particle p(pos, Vec2(0, 0), 1.0, 3.0);
                p.setCharge((i % 2 == 0) ? 1.0 : -1.0);
                particles->addParticle(std::move(p));
            }
            break;
            
        case SimulationMode::SANDBOX:
            particles->createParticles(config.initial_particle_count, center, 150.0);
            break;
    }
}

void Simulation::handleMouseClick(int x, int y, bool left_button) {
    mouse_position = Vec2(x, y);
    
    if (left_button) {
        // 왼쪽 클릭: 입자 생성
        spawnParticlesAtMouse(10);
    } else {
        // 오른쪽 클릭: 폭발 효과
        ParticleEffect explosion(ParticleEffect::EffectType::EXPLOSION);
        explosion.setParticleCount(50);
        explosion.trigger(mouse_position, *particles);
    }
}

void Simulation::handleMouseDrag(int x, int y) {
    mouse_position = Vec2(x, y);
    
    if (mouse_dragging) {
        // 드래그 중 입자 생성
        spawnParticlesAtMouse(3);
    }
}

void Simulation::handleKeyPress(char key) {
    switch (key) {
        case '1':
            setMode(SimulationMode::GRAVITY);
            std::cout << "Mode: GRAVITY\n";
            break;
        case '2':
            setMode(SimulationMode::ATTRACTION);
            std::cout << "Mode: ATTRACTION\n";
            break;
        case '3':
            setMode(SimulationMode::REPULSION);
            std::cout << "Mode: REPULSION\n";
            break;
        case '4':
            setMode(SimulationMode::VORTEX);
            std::cout << "Mode: VORTEX\n";
            break;
        case '5':
            setMode(SimulationMode::FLUID);
            std::cout << "Mode: FLUID\n";
            break;
        case '6':
            setMode(SimulationMode::ELECTRO);
            std::cout << "Mode: ELECTRO\n";
            break;
        case ' ':
            togglePause();
            std::cout << (config.paused ? "PAUSED\n" : "RESUMED\n");
            break;
        case 'r':
        case 'R':
            resetSimulation();
            std::cout << "Simulation RESET\n";
            break;
        case 't':
        case 'T':
            config.show_trails = !config.show_trails;
            std::cout << "Trails: " << (config.show_trails ? "ON\n" : "OFF\n");
            break;
        case '+':
        case '=':
            config.time_scale *= 1.5;
            std::cout << "Time scale: " << config.time_scale << "x\n";
            break;
        case '-':
        case '_':
            config.time_scale /= 1.5;
            std::cout << "Time scale: " << config.time_scale << "x\n";
            break;
    }
}

void Simulation::spawnParticlesAtMouse(int count) {
    for (int i = 0; i < count; ++i) {
        Vec2 offset(
            (rand() % 20) - 10,
            (rand() % 20) - 10
        );
        Vec2 vel(
            (rand() % 100) - 50,
            (rand() % 100) - 50
        );
        
        Particle p(mouse_position + offset, vel, 1.0, 3.0);
        particles->addParticle(std::move(p));
    }
}

// ==================== SimulationPresets ====================

void SimulationPresets::setupGravityMode(PhysicsEngine& engine, ParticleCollection& particles) {
    auto& settings = engine.getSettings();
    settings.gravity = Vec2(0, 98.0);
    settings.enable_collisions = true;
    settings.enable_boundary_collision = true;
    engine.setSettings(settings);
    
    // 약간의 공기 저항
    auto drag = std::make_shared<DragForce>(0.01);
    engine.addForce(drag);
}

void SimulationPresets::setupAttractionMode(PhysicsEngine& engine, ParticleCollection& particles) {
    auto& settings = engine.getSettings();
    settings.gravity = Vec2(0, 0);
    settings.enable_collisions = false;
    settings.enable_boundary_collision = false;
    engine.setSettings(settings);
    
    // 입자 간 인력
    auto attraction = std::make_shared<AttractionForce>(50.0, 5.0, 200.0);
    engine.addForce(attraction);
    
    // 모든 입자 쌍에 인력 적용
    for (auto& p : particles.getParticles()) {
        p.setAffectedByGravity(false);
    }
}

void SimulationPresets::setupRepulsionMode(PhysicsEngine& engine, ParticleCollection& particles) {
    auto& settings = engine.getSettings();
    settings.gravity = Vec2(0, 0);
    settings.enable_collisions = true;
    settings.enable_boundary_collision = true;
    engine.setSettings(settings);
    
    // 입자 간 척력
    auto repulsion = std::make_shared<AttractionForce>(-100.0, 5.0, 100.0);
    engine.addForce(repulsion);
    
    for (auto& p : particles.getParticles()) {
        p.setAffectedByGravity(false);
    }
}

void SimulationPresets::setupVortexMode(PhysicsEngine& engine, ParticleCollection& particles, 
                                       const Vec2& center) {
    auto& settings = engine.getSettings();
    settings.gravity = Vec2(0, 0);
    settings.enable_collisions = false;
    settings.enable_boundary_collision = true;
    engine.setSettings(settings);
    
    // 소용돌이 힘
    auto vortex = std::make_shared<VortexForce>(center, 100.0, 300.0);
    engine.addForce(vortex);
    
    // 약간의 감쇠
    auto drag = std::make_shared<DragForce>(0.02);
    engine.addForce(drag);
    
    for (auto& p : particles.getParticles()) {
        p.setAffectedByGravity(false);
    }
}

void SimulationPresets::setupFluidMode(PhysicsEngine& engine, ParticleCollection& particles) {
    auto& settings = engine.getSettings();
    settings.gravity = Vec2(0, 98.0);
    settings.enable_collisions = true;
    settings.enable_boundary_collision = true;
    engine.setSettings(settings);
    
    // 유체는 FluidSimulator에서 처리
}

void SimulationPresets::setupElectroMode(PhysicsEngine& engine, ParticleCollection& particles) {
    auto& settings = engine.getSettings();
    settings.gravity = Vec2(0, 0);
    settings.enable_collisions = true;
    settings.enable_boundary_collision = true;
    engine.setSettings(settings);
    
    // 전하 설정
    auto& parts = particles.getParticles();
    for (size_t i = 0; i < parts.size(); ++i) {
        parts[i].setCharge((i % 2 == 0) ? 1.0 : -1.0);
        parts[i].setAffectedByGravity(false);
    }
}

void SimulationPresets::createGalaxy(ParticleCollection& particles, const Vec2& center, int count) {
    for (int i = 0; i < count; ++i) {
        double angle = (2.0 * M_PI * i) / count;
        double radius = 50.0 + (rand() % 150);
        
        Vec2 pos = center + Vec2::fromAngle(angle) * radius;
        
        // 궤도 속도
        double speed = std::sqrt(1000.0 / radius);  // 간단한 케플러 속도
        Vec2 vel = Vec2::fromAngle(angle + M_PI / 2) * speed;
        
        Particle p(pos, vel, 1.0, 2.0);
        particles.addParticle(std::move(p));
    }
}

void SimulationPresets::createExplosion(ParticleCollection& particles, const Vec2& center, int count) {
    for (int i = 0; i < count; ++i) {
        double angle = (2.0 * M_PI * i) / count;
        double speed = 100.0 + (rand() % 100);
        
        Vec2 vel = Vec2::fromAngle(angle) * speed;
        
        Particle p(center, vel, 1.0, 3.0);
        p.setLifetime(3.0);
        particles.addParticle(std::move(p));
    }
}

void SimulationPresets::createGrid(ParticleCollection& particles, int rows, int cols) {
    particles.createGrid(rows, cols, Vec2(100, 100), 15.0);
}

void SimulationPresets::createCircle(ParticleCollection& particles, const Vec2& center, 
                                    double radius, int count) {
    particles.createCircle(count, center, radius);
}