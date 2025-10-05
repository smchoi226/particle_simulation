#ifndef PHYSICS_ENGINE_H
#define PHYSICS_ENGINE_H

#include "Particle.h"
#include "QuadTree.h"
#include <vector>
#include <functional>

// 힘 타입 열거형
enum class ForceType {
    GRAVITY,          // 중력
    ATTRACTION,       // 인력
    REPULSION,        // 척력
    DRAG,            // 공기 저항
    FRICTION,        // 마찰력
    SPRING,          // 스프링
    VORTEX,          // 소용돌이
    WIND,            // 바람
    CUSTOM           // 사용자 정의
};

// 힘 함수 타입
using ForceFunction = std::function<Vec2(Particle&, double)>;
using InteractionForceFunction = std::function<Vec2(Particle&, Particle&, double)>;

// 힘 적용기 클래스
class Force {
public:
    Force(ForceType type, const Vec2& strength = Vec2(0, 0));
    virtual ~Force() = default;
    
    virtual void apply(Particle& particle, double dt) = 0;
    virtual void apply(std::vector<Particle>& particles, double dt);
    virtual void apply(ParticleCollection& collection, double dt);
    
    void setStrength(const Vec2& str) { strength = str; }
    Vec2 getStrength() const { return strength; }
    
    void setEnabled(bool enabled) { is_enabled = enabled; }
    bool isEnabled() const { return is_enabled; }
    
    ForceType getType() const { return type; }
    
protected:
    ForceType type;
    Vec2 strength;
    bool is_enabled;
};

// 중력
class GravityForce : public Force {
public:
    GravityForce(const Vec2& gravity = Vec2(0, 98.0));
    void apply(Particle& particle, double dt) override;
};

// 인력/척력 (입자 간)
class AttractionForce : public Force {
public:
    AttractionForce(double strength = 100.0, double min_distance = 5.0, double max_distance = 200.0);
    
    void apply(Particle& particle, double dt) override;
    void applyBetween(Particle& p1, Particle& p2, double dt);
    void applyToAll(std::vector<Particle>& particles, double dt);
    void applyToAll(ParticleCollection& collection, double dt);
    
    void setMinDistance(double dist) { min_distance = dist; }
    void setMaxDistance(double dist) { max_distance = dist; }
    
private:
    double attraction_strength;
    double min_distance;
    double max_distance;
};

// 점 인력/척력
class PointAttractionForce : public Force {
public:
    PointAttractionForce(const Vec2& point, double strength = 100.0);
    
    void apply(Particle& particle, double dt) override;
    
    void setPoint(const Vec2& p) { attraction_point = p; }
    Vec2 getPoint() const { return attraction_point; }
    
private:
    Vec2 attraction_point;
    double attraction_strength;
};

// 공기 저항
class DragForce : public Force {
public:
    DragForce(double coefficient = 0.01);
    void apply(Particle& particle, double dt) override;
    
private:
    double drag_coefficient;
};

// 마찰력
class FrictionForce : public Force {
public:
    FrictionForce(double coefficient = 0.1);
    void apply(Particle& particle, double dt) override;
    
private:
    double friction_coefficient;
};

// 스프링 힘
class SpringForce : public Force {
public:
    SpringForce(Particle* p1, Particle* p2, double k, double rest_length);
    
    void apply(Particle& particle, double dt) override;
    void applyToConnectedParticles(double dt);
    
private:
    Particle* particle1;
    Particle* particle2;
    double spring_constant;
    double rest_length;
    double damping;
};

// 소용돌이 힘
class VortexForce : public Force {
public:
    VortexForce(const Vec2& center, double strength = 50.0, double radius = 200.0);
    
    void apply(Particle& particle, double dt) override;
    
    void setCenter(const Vec2& c) { vortex_center = c; }
    Vec2 getCenter() const { return vortex_center; }
    
    void setRadius(double r) { vortex_radius = r; }
    double getRadius() const { return vortex_radius; }
    
private:
    Vec2 vortex_center;
    double vortex_strength;
    double vortex_radius;
};

// 바람 힘
class WindForce : public Force {
public:
    WindForce(const Vec2& direction, double strength = 10.0);
    
    void apply(Particle& particle, double dt) override;
    
    void setWindDirection(const Vec2& dir) { wind_direction = dir.normalized(); }
    void setTurbulence(double turb) { turbulence = turb; }
    
private:
    Vec2 wind_direction;
    double wind_strength;
    double turbulence;
};

// 사용자 정의 힘
class CustomForce : public Force {
public:
    CustomForce(ForceFunction func);
    void apply(Particle& particle, double dt) override;
    
private:
    ForceFunction force_function;
};

// 물리 시뮬레이션 설정
struct PhysicsSettings {
    Vec2 gravity;
    double time_scale;
    double max_velocity;
    bool enable_collisions;
    bool enable_boundary_collision;
    Rectangle boundary;
    
    // 수치 적분 방법
    enum class IntegrationMethod {
        EULER,
        VERLET,
        RK4
    };
    IntegrationMethod integration_method;
    
    // 충돌 감지 방법
    CollisionDetector::Method collision_method;
    
    PhysicsSettings()
        : gravity(0, 98.0),
          time_scale(1.0),
          max_velocity(1000.0),
          enable_collisions(true),
          enable_boundary_collision(true),
          boundary(400, 300, 800, 600),
          integration_method(IntegrationMethod::VERLET),
          collision_method(CollisionDetector::Method::QUADTREE)
    {}
};

// 물리 엔진 클래스
class PhysicsEngine {
public:
    PhysicsEngine();
    ~PhysicsEngine();
    
    // 업데이트
    void update(ParticleCollection& collection, double dt);
    void step(ParticleCollection& collection, double dt);
    
    // 힘 관리
    void addForce(std::shared_ptr<Force> force);
    void removeForce(std::shared_ptr<Force> force);
    void clearForces();
    std::vector<std::shared_ptr<Force>>& getForces() { return forces; }
    
    // 설정
    void setSettings(const PhysicsSettings& settings);
    PhysicsSettings& getSettings() { return settings; }
    const PhysicsSettings& getSettings() const { return settings; }
    
    void setGravity(const Vec2& g) { settings.gravity = g; }
    Vec2 getGravity() const { return settings.gravity; }
    
    void setTimeScale(double scale) { settings.time_scale = scale; }
    double getTimeScale() const { return settings.time_scale; }
    
    void setBoundary(const Rectangle& bounds) { settings.boundary = bounds; }
    Rectangle getBoundary() const { return settings.boundary; }
    
    void setCollisionsEnabled(bool enabled) { settings.enable_collisions = enabled; }
    bool areCollisionsEnabled() const { return settings.enable_collisions; }
    
    // 충돌 감지기 접근
    CollisionDetector& getCollisionDetector() { return *collision_detector; }
    
    // 통계
    int getCollisionCount() const { return last_collision_count; }
    double getLastUpdateTime() const { return last_update_time; }
    double getTotalEnergy(ParticleCollection& collection) const;
    
    // 제약 조건
    void addConstraint(std::function<void(Particle&)> constraint);
    void clearConstraints();
    
private:
    PhysicsSettings settings;
    std::vector<std::shared_ptr<Force>> forces;
    std::unique_ptr<CollisionDetector> collision_detector;
    std::vector<std::function<void(Particle&)>> constraints;
    
    // 통계
    int last_collision_count;
    double last_update_time;
    
    // 내부 함수
    void applyForces(ParticleCollection& collection, double dt);
    void integrate(ParticleCollection& collection, double dt);
    void handleCollisions(ParticleCollection& collection);
    void applyConstraints(ParticleCollection& collection);
    void handleBoundaryCollisions(ParticleCollection& collection);
};

// 입자 제약 조건 클래스
class Constraint {
public:
    virtual ~Constraint() = default;
    virtual void apply(Particle& particle) = 0;
    virtual void apply(ParticleCollection& collection);
};

// 위치 제약
class PositionConstraint : public Constraint {
public:
    PositionConstraint(const Vec2& pos, double radius);
    void apply(Particle& particle) override;
    
private:
    Vec2 position;
    double constraint_radius;
};

// 거리 제약 (두 입자 사이)
class DistanceConstraint : public Constraint {
public:
    DistanceConstraint(Particle* p1, Particle* p2, double distance);
    void apply(Particle& particle) override;
    void apply(ParticleCollection& collection) override;
    
private:
    Particle* particle1;
    Particle* particle2;
    double target_distance;
};

// 속도 제한 제약
class VelocityConstraint : public Constraint {
public:
    VelocityConstraint(double max_vel);
    void apply(Particle& particle) override;
    
private:
    double max_velocity;
};

// 영역 제약
class BoundaryConstraint : public Constraint {
public:
    BoundaryConstraint(const Rectangle& bounds, bool bounce = true);
    void apply(Particle& particle) override;
    
private:
    Rectangle boundary;
    bool should_bounce;
};

// 전자기력 계산기
class ElectromagneticForce {
public:
    static Vec2 coulombForce(const Particle& p1, const Particle& p2, double k = 8.99e9);
    static Vec2 magneticForce(const Particle& p1, const Particle& p2, const Vec2& magnetic_field);
    static void applyElectricField(ParticleCollection& collection, const Vec2& field);
};

// 유체 역학 시뮬레이터 (간단한 SPH)
class FluidSimulator {
public:
    FluidSimulator(double smoothing_radius = 10.0);
    
    void update(ParticleCollection& collection, double dt);
    
    void setSmoothingRadius(double radius) { smoothing_radius = radius; }
    void setRestDensity(double density) { rest_density = density; }
    void setStiffness(double k) { stiffness = k; }
    void setViscosity(double visc) { viscosity = visc; }
    
private:
    double smoothing_radius;
    double rest_density;
    double stiffness;
    double viscosity;
    
    double kernelPoly6(double r_squared) const;
    Vec2 kernelSpikyGradient(const Vec2& r) const;
    double kernelViscosityLaplacian(double r) const;
    
    void computeDensities(ParticleCollection& collection);
    void computePressures(ParticleCollection& collection);
    void applyPressureForces(ParticleCollection& collection);
    void applyViscosityForces(ParticleCollection& collection);
    
    std::vector<double> densities;
    std::vector<double> pressures;
};

// 입자 상호작용 시스템
class ParticleInteraction {
public:
    using InteractionCallback = std::function<void(Particle&, Particle&, double)>;
    
    ParticleInteraction();
    
    void addInteraction(ParticleType type1, ParticleType type2, InteractionCallback callback);
    void processInteractions(ParticleCollection& collection, double dt);
    
    void setInteractionRadius(double radius) { interaction_radius = radius; }
    double getInteractionRadius() const { return interaction_radius; }
    
private:
    struct InteractionRule {
        ParticleType type1;
        ParticleType type2;
        InteractionCallback callback;
    };
    
    std::vector<InteractionRule> rules;
    double interaction_radius;
};

// 힘장 (Force Field)
class ForceField {
public:
    enum class FieldType {
        UNIFORM,        // 균일한 힘
        RADIAL,         // 방사형
        TURBULENT,      // 난류
        PERLIN_NOISE    // 펄린 노이즈 기반
    };
    
    ForceField(FieldType type = FieldType::UNIFORM);
    
    Vec2 getForceAt(const Vec2& position, double time) const;
    void apply(ParticleCollection& collection, double time, double dt);
    
    void setType(FieldType type) { field_type = type; }
    void setStrength(double strength) { field_strength = strength; }
    void setCenter(const Vec2& center) { field_center = center; }
    void setNoiseScale(double scale) { noise_scale = scale; }
    
private:
    FieldType field_type;
    double field_strength;
    Vec2 field_center;
    double noise_scale;
    
    double perlinNoise(double x, double y) const;
    Vec2 perlinNoiseGradient(double x, double y) const;
};

// 입자 생명주기 관리
class ParticleLifecycleManager {
public:
    ParticleLifecycleManager();
    
    void update(ParticleCollection& collection, double dt);
    
    // 페이드 아웃 효과
    void enableFadeOut(bool enabled) { fade_out_enabled = enabled; }
    void setFadeOutDuration(double duration) { fade_out_duration = duration; }
    
    // 색상 전환 효과
    void enableColorTransition(bool enabled) { color_transition_enabled = enabled; }
    void setColorTransition(const Color& start, const Color& end);
    
    // 크기 변화 효과
    void enableSizeTransition(bool enabled) { size_transition_enabled = enabled; }
    void setSizeTransition(double start, double end);
    
private:
    bool fade_out_enabled;
    double fade_out_duration;
    
    bool color_transition_enabled;
    Color start_color;
    Color end_color;
    
    bool size_transition_enabled;
    double start_size;
    double end_size;
    
    void updateParticleLifecycle(Particle& particle, double dt);
};

// 입자 그룹 (함께 움직이는 입자들)
class ParticleGroup {
public:
    ParticleGroup();
    
    void addParticle(Particle* particle);
    void removeParticle(Particle* particle);
    void clear();
    
    std::vector<Particle*>& getParticles() { return particles; }
    
    // 그룹 단위 변환
    void translate(const Vec2& offset);
    void rotate(double angle, const Vec2& pivot);
    void scale(double factor, const Vec2& center);
    
    // 그룹 속성
    Vec2 getCenterOfMass() const;
    Vec2 getAverageVelocity() const;
    double getTotalMass() const;
    
    // 그룹 힘 적용
    void applyForceToAll(const Vec2& force);
    void applyImpulseToAll(const Vec2& impulse);
    
private:
    std::vector<Particle*> particles;
};

// 입자 이펙트 시스템
class ParticleEffect {
public:
    enum class EffectType {
        EXPLOSION,
        FOUNTAIN,
        SMOKE,
        FIRE,
        SPARKLES,
        TRAIL,
        RAIN,
        SNOW
    };
    
    ParticleEffect(EffectType type);
    
    void trigger(const Vec2& position, ParticleCollection& collection);
    void update(ParticleCollection& collection, double dt);
    
    void setDuration(double duration) { effect_duration = duration; }
    void setParticleCount(int count) { particle_count = count; }
    void setIntensity(double intensity) { effect_intensity = intensity; }
    
private:
    EffectType type;
    double effect_duration;
    int particle_count;
    double effect_intensity;
    double elapsed_time;
    bool is_active;
    Vec2 effect_position;
    
    void createExplosion(const Vec2& position, ParticleCollection& collection);
    void createFountain(const Vec2& position, ParticleCollection& collection);
    void createSmoke(const Vec2& position, ParticleCollection& collection);
    void createFire(const Vec2& position, ParticleCollection& collection);
};

// 입자 물리 유틸리티
class PhysicsUtils {
public:
    // 에너지 계산
    static double computeKineticEnergy(const ParticleCollection& collection);
    static double computePotentialEnergy(const ParticleCollection& collection, const Vec2& gravity);
    static double computeTotalEnergy(const ParticleCollection& collection, const Vec2& gravity);
    
    // 운동량 계산
    static Vec2 computeTotalMomentum(const ParticleCollection& collection);
    static Vec2 computeAngularMomentum(const ParticleCollection& collection, const Vec2& pivot);
    
    // 질량 중심
    static Vec2 computeCenterOfMass(const ParticleCollection& collection);
    
    // 충돌 계산
    static bool checkCollision(const Particle& p1, const Particle& p2);
    static Vec2 computeCollisionNormal(const Particle& p1, const Particle& p2);
    static void resolveCollision(Particle& p1, Particle& p2, double restitution = 0.8);
    
    // 거리 및 방향
    static Vec2 getDirection(const Particle& from, const Particle& to);
    static double getDistance(const Particle& p1, const Particle& p2);
    
    // 속도 변환
    static Vec2 velocityAfterCollision(const Particle& p1, const Particle& p2, const Vec2& normal);
    
    // 반사
    static Vec2 reflect(const Vec2& velocity, const Vec2& normal);
    
    // 회전
    static Vec2 rotateAround(const Vec2& point, const Vec2& pivot, double angle);
};

// 벡터장 시각화 헬퍼
class VectorFieldVisualizer {
public:
    VectorFieldVisualizer(int grid_width, int grid_height, double cell_size);
    
    void update(const ForceField& field, double time);
    void sample(const std::function<Vec2(const Vec2&)>& field_function);
    
    struct GridPoint {
        Vec2 position;
        Vec2 vector;
        double magnitude;
    };
    
    const std::vector<std::vector<GridPoint>>& getGrid() const { return grid; }
    
private:
    int width;
    int height;
    double cell_size;
    std::vector<std::vector<GridPoint>> grid;
};

#endif // PHYSICS_ENGINE_H