#ifndef SIMULATION_H
#define SIMULATION_H

#include "Particle.h"
#include "PhysicsEngine.h"
#include <memory>
#include <string>

// 시뮬레이션 모드
enum class SimulationMode {
    GRAVITY,         // 중력 시뮬레이션
    ATTRACTION,      // 인력 시뮬레이션
    REPULSION,       // 척력 시뮬레이션
    VORTEX,          // 소용돌이
    FLUID,           // 유체
    ELECTRO,         // 전자기력
    SANDBOX          // 샌드박스 (자유)
};

// 시뮬레이션 통계
struct SimulationStats {
    int particle_count;
    int alive_count;
    double fps;
    double physics_time;
    double render_time;
    double total_energy;
    Vec2 center_of_mass;
    int collision_count;
    
    SimulationStats()
        : particle_count(0), alive_count(0), fps(0), physics_time(0),
          render_time(0), total_energy(0), center_of_mass(0, 0), collision_count(0)
    {}
};

// 시뮬레이션 설정
struct SimulationConfig {
    int window_width;
    int window_height;
    int target_fps;
    int initial_particle_count;
    SimulationMode initial_mode;
    bool show_stats;
    bool show_trails;
    bool paused;
    double time_scale;
    
    SimulationConfig()
        : window_width(800), window_height(600), target_fps(60),
          initial_particle_count(500), initial_mode(SimulationMode::GRAVITY),
          show_stats(true), show_trails(false), paused(false), time_scale(1.0)
    {}
};

// 메인 시뮬레이션 클래스
class Simulation {
public:
    Simulation(const SimulationConfig& config);
    ~Simulation();
    
    // 초기화 및 정리
    bool initialize();
    void cleanup();
    
    // 메인 루프
    void run();
    void update(double dt);
    
    // 모드 전환
    void setMode(SimulationMode mode);
    SimulationMode getMode() const { return current_mode; }
    
    // 입자 관리
    void addParticles(int count, const Vec2& position);
    void clearParticles();
    void resetSimulation();
    
    // 설정
    void setTimeScale(double scale) { config.time_scale = scale; }
    void setPaused(bool paused) { config.paused = paused; }
    void togglePause() { config.paused = !config.paused; }
    
    void setShowStats(bool show) { config.show_stats = show; }
    void setShowTrails(bool show) { config.show_trails = show; }
    
    // 통계
    const SimulationStats& getStats() const { return stats; }
    
    // 입력 처리
    void handleMouseClick(int x, int y, bool left_button);
    void handleMouseDrag(int x, int y);
    void handleKeyPress(char key);
    
private:
    SimulationConfig config;
    SimulationMode current_mode;
    
    // 핵심 컴포넌트
    std::unique_ptr<ParticleCollection> particles;
    std::unique_ptr<PhysicsEngine> physics_engine;
    std::unique_ptr<FluidSimulator> fluid_simulator;
    
    // 이미터
    std::vector<std::unique_ptr<ParticleEmitter>> emitters;
    
    // 힘 관리
    std::vector<std::shared_ptr<Force>> active_forces;
    
    // 통계
    SimulationStats stats;
    double accumulator;
    double last_frame_time;
    int frame_count;
    double fps_timer;
    
    // 마우스 상태
    Vec2 mouse_position;
    bool mouse_dragging;
    Vec2 drag_start;
    
    // 내부 함수
    void setupMode(SimulationMode mode);
    void updateStats(double dt);
    void updatePhysics(double dt);
    void spawnParticlesAtMouse(int count);
    void createInitialParticles();
};

// 시뮬레이션 프리셋
class SimulationPresets {
public:
    static void setupGravityMode(PhysicsEngine& engine, ParticleCollection& particles);
    static void setupAttractionMode(PhysicsEngine& engine, ParticleCollection& particles);
    static void setupRepulsionMode(PhysicsEngine& engine, ParticleCollection& particles);
    static void setupVortexMode(PhysicsEngine& engine, ParticleCollection& particles, const Vec2& center);
    static void setupFluidMode(PhysicsEngine& engine, ParticleCollection& particles);
    static void setupElectroMode(PhysicsEngine& engine, ParticleCollection& particles);
    
    static void createGalaxy(ParticleCollection& particles, const Vec2& center, int count);
    static void createExplosion(ParticleCollection& particles, const Vec2& center, int count);
    static void createGrid(ParticleCollection& particles, int rows, int cols);
    static void createCircle(ParticleCollection& particles, const Vec2& center, double radius, int count);
};

#endif // SIMULATION_H