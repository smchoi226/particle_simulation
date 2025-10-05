#include "PhysicsEngine.h"
#include <cmath>
#include <random>
#include <chrono>
#include <algorithm>

static std::mt19937 physics_rng(static_cast<unsigned>(std::time(nullptr)));

// ==================== Force 클래스 ====================

Force::Force(ForceType type, const Vec2& strength)
    : type(type), strength(strength), is_enabled(true)
{
}

void Force::apply(std::vector<Particle>& particles, double dt) {
    if (!is_enabled) return;
    for (auto& p : particles) {
        if (p.isAlive() && !p.isStatic()) {
            apply(p, dt);
        }
    }
}

void Force::apply(ParticleCollection& collection, double dt) {
    if (!is_enabled) return;
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic()) {
            apply(p, dt);
        }
    }
}

// ==================== GravityForce ====================

GravityForce::GravityForce(const Vec2& gravity)
    : Force(ForceType::GRAVITY, gravity)
{
}

void GravityForce::apply(Particle& particle, double dt) {
    if (particle.isAffectedByGravity()) {
        Vec2 force = strength * particle.getMass();
        particle.applyForce(force);
    }
}

// ==================== AttractionForce ====================

AttractionForce::AttractionForce(double strength, double min_dist, double max_dist)
    : Force(ForceType::ATTRACTION),
      attraction_strength(strength),
      min_distance(min_dist),
      max_distance(max_dist)
{
}

void AttractionForce::apply(Particle& particle, double dt) {
    // 단일 입자에는 적용 불가 (다른 입자가 필요)
}

void AttractionForce::applyBetween(Particle& p1, Particle& p2, double dt) {
    Vec2 diff = p2.getPosition() - p1.getPosition();
    double distance = diff.length();
    
    if (distance < min_distance || distance > max_distance) return;
    if (distance == 0) return;
    
    Vec2 direction = diff / distance;
    double force_magnitude = attraction_strength * p1.getMass() * p2.getMass() / (distance * distance);
    
    Vec2 force = direction * force_magnitude;
    p1.applyForce(force);
    p2.applyForce(force * -1.0);
}

void AttractionForce::applyToAll(std::vector<Particle>& particles, double dt) {
    if (!is_enabled) return;
    
    for (size_t i = 0; i < particles.size(); ++i) {
        for (size_t j = i + 1; j < particles.size(); ++j) {
            if (particles[i].isAlive() && particles[j].isAlive() &&
                !particles[i].isStatic() && !particles[j].isStatic()) {
                applyBetween(particles[i], particles[j], dt);
            }
        }
    }
}

void AttractionForce::applyToAll(ParticleCollection& collection, double dt) {
    applyToAll(collection.getParticles(), dt);
}

// ==================== PointAttractionForce ====================

PointAttractionForce::PointAttractionForce(const Vec2& point, double strength)
    : Force(ForceType::ATTRACTION),
      attraction_point(point),
      attraction_strength(strength)
{
}

void PointAttractionForce::apply(Particle& particle, double dt) {
    Vec2 diff = attraction_point - particle.getPosition();
    double distance = diff.length();
    
    if (distance == 0) return;
    
    Vec2 direction = diff / distance;
    double force_magnitude = attraction_strength * particle.getMass() / (distance * distance + 1.0);
    
    Vec2 force = direction * force_magnitude;
    particle.applyForce(force);
}

// ==================== DragForce ====================

DragForce::DragForce(double coefficient)
    : Force(ForceType::DRAG), drag_coefficient(coefficient)
{
}

void DragForce::apply(Particle& particle, double dt) {
    Vec2 velocity = particle.getVelocity();
    double speed = velocity.length();
    
    if (speed == 0) return;
    
    Vec2 drag_direction = velocity / speed;
    double drag_magnitude = drag_coefficient * speed * speed;
    
    Vec2 drag = drag_direction * (-drag_magnitude);
    particle.applyForce(drag);
}

// ==================== FrictionForce ====================

FrictionForce::FrictionForce(double coefficient)
    : Force(ForceType::FRICTION), friction_coefficient(coefficient)
{
}

void FrictionForce::apply(Particle& particle, double dt) {
    Vec2 velocity = particle.getVelocity();
    double speed = velocity.length();
    
    if (speed == 0) return;
    
    Vec2 friction = velocity * (-friction_coefficient);
    particle.applyForce(friction);
}

// ==================== SpringForce ====================

SpringForce::SpringForce(Particle* p1, Particle* p2, double k, double rest_length)
    : Force(ForceType::SPRING),
      particle1(p1),
      particle2(p2),
      spring_constant(k),
      rest_length(rest_length),
      damping(0.1)
{
}

void SpringForce::apply(Particle& particle, double dt) {
    // 이 메서드는 사용하지 않음
}

void SpringForce::applyToConnectedParticles(double dt) {
    if (!particle1 || !particle2) return;
    if (!is_enabled) return;
    
    Vec2 diff = particle2->getPosition() - particle1->getPosition();
    double distance = diff.length();
    
    if (distance == 0) return;
    
    Vec2 direction = diff / distance;
    double displacement = distance - rest_length;
    
    // 후크의 법칙
    double spring_force = spring_constant * displacement;
    
    // 감쇠
    Vec2 relative_velocity = particle2->getVelocity() - particle1->getVelocity();
    double damping_force = damping * relative_velocity.dot(direction);
    
    double total_force = spring_force + damping_force;
    Vec2 force = direction * total_force;
    
    particle1->applyForce(force);
    particle2->applyForce(force * -1.0);
}

// ==================== VortexForce ====================

VortexForce::VortexForce(const Vec2& center, double strength, double radius)
    : Force(ForceType::VORTEX),
      vortex_center(center),
      vortex_strength(strength),
      vortex_radius(radius)
{
}

void VortexForce::apply(Particle& particle, double dt) {
    Vec2 diff = particle.getPosition() - vortex_center;
    double distance = diff.length();
    
    if (distance == 0 || distance > vortex_radius) return;
    
    // 회전 방향 (수직)
    Vec2 tangent = diff.perpendicular().normalized();
    
    // 거리에 따른 힘 감소
    double falloff = 1.0 - (distance / vortex_radius);
    double force_magnitude = vortex_strength * falloff;
    
    // 중심으로 끌어당기는 힘도 추가
    Vec2 radial = diff.normalized() * (-force_magnitude * 0.3);
    
    Vec2 force = tangent * force_magnitude + radial;
    particle.applyForce(force);
}

// ==================== WindForce ====================

WindForce::WindForce(const Vec2& direction, double strength)
    : Force(ForceType::WIND),
      wind_direction(direction.normalized()),
      wind_strength(strength),
      turbulence(0.0)
{
}

void WindForce::apply(Particle& particle, double dt) {
    Vec2 wind = wind_direction * wind_strength;
    
    // 난류 추가
    if (turbulence > 0) {
        std::uniform_real_distribution<double> dist(-turbulence, turbulence);
        wind += Vec2(dist(physics_rng), dist(physics_rng));
    }
    
    particle.applyForce(wind);
}

// ==================== CustomForce ====================

CustomForce::CustomForce(ForceFunction func)
    : Force(ForceType::CUSTOM), force_function(func)
{
}

void CustomForce::apply(Particle& particle, double dt) {
    Vec2 force = force_function(particle, dt);
    particle.applyForce(force);
}

// ==================== PhysicsEngine ====================

PhysicsEngine::PhysicsEngine()
    : last_collision_count(0),
      last_update_time(0.0)
{
    collision_detector = std::make_unique<CollisionDetector>(settings.collision_method);
    collision_detector->setBounds(settings.boundary);
}

PhysicsEngine::~PhysicsEngine() {
}

void PhysicsEngine::update(ParticleCollection& collection, double dt) {
    auto start_time = std::chrono::high_resolution_clock::now();
    
    dt *= settings.time_scale;
    
    // 1. 힘 적용
    applyForces(collection, dt);
    
    // 2. 수치 적분
    integrate(collection, dt);
    
    // 3. 충돌 처리
    if (settings.enable_collisions) {
        handleCollisions(collection);
    }
    
    // 4. 경계 충돌
    if (settings.enable_boundary_collision) {
        handleBoundaryCollisions(collection);
    }
    
    // 5. 제약 조건 적용
    applyConstraints(collection);
    
    // 6. 죽은 입자 제거
    collection.removeDeadParticles();
    
    auto end_time = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end_time - start_time;
    last_update_time = elapsed.count();
}

void PhysicsEngine::step(ParticleCollection& collection, double dt) {
    update(collection, dt);
}

void PhysicsEngine::addForce(std::shared_ptr<Force> force) {
    forces.push_back(force);
}

void PhysicsEngine::removeForce(std::shared_ptr<Force> force) {
    forces.erase(std::remove(forces.begin(), forces.end(), force), forces.end());
}

void PhysicsEngine::clearForces() {
    forces.clear();
}

void PhysicsEngine::setSettings(const PhysicsSettings& new_settings) {
    settings = new_settings;
    collision_detector->setMethod(settings.collision_method);
    collision_detector->setBounds(settings.boundary);
}

double PhysicsEngine::getTotalEnergy(ParticleCollection& collection) const {
    return PhysicsUtils::computeTotalEnergy(collection, settings.gravity);
}

void PhysicsEngine::addConstraint(std::function<void(Particle&)> constraint) {
    constraints.push_back(constraint);
}

void PhysicsEngine::clearConstraints() {
    constraints.clear();
}

void PhysicsEngine::applyForces(ParticleCollection& collection, double dt) {
    // 중력 적용
    if (!settings.gravity.isZero()) {
        for (auto& p : collection.getParticles()) {
            if (p.isAlive() && !p.isStatic() && p.isAffectedByGravity()) {
                Vec2 gravity_force = settings.gravity * p.getMass();
                p.applyForce(gravity_force);
            }
        }
    }
    
    // 모든 힘 적용
    for (auto& force : forces) {
        if (force->isEnabled()) {
            force->apply(collection, dt);
        }
    }
}

void PhysicsEngine::integrate(ParticleCollection& collection, double dt) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic() && !p.isFrozen()) {
            // 적분 방법에 따라 선택
            switch (settings.integration_method) {
                case PhysicsSettings::IntegrationMethod::EULER:
                    p.eulerIntegrate(dt);
                    break;
                case PhysicsSettings::IntegrationMethod::VERLET:
                    p.verletIntegrate(dt);
                    break;
                case PhysicsSettings::IntegrationMethod::RK4:
                    p.rk4Integrate(dt);
                    break;
            }
            
            // 최대 속도 제한
            if (settings.max_velocity > 0) {
                p.limitSpeed(settings.max_velocity);
            }
        }
    }
}

void PhysicsEngine::handleCollisions(ParticleCollection& collection) {
    std::vector<CollisionPair> collisions;
    collision_detector->detectCollisions(collection, collisions);
    last_collision_count = collisions.size();
}

void PhysicsEngine::applyConstraints(ParticleCollection& collection) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic()) {
            for (auto& constraint : constraints) {
                constraint(p);
            }
        }
    }
}

void PhysicsEngine::handleBoundaryCollisions(ParticleCollection& collection) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic()) {
            p.bounceOffBounds(
                settings.boundary.x - settings.boundary.width / 2,
                settings.boundary.y - settings.boundary.height / 2,
                settings.boundary.x + settings.boundary.width / 2,
                settings.boundary.y + settings.boundary.height / 2
            );
        }
    }
}

// ==================== Constraint 클래스 ====================

void Constraint::apply(ParticleCollection& collection) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic()) {
            apply(p);
        }
    }
}

// ==================== PositionConstraint ====================

PositionConstraint::PositionConstraint(const Vec2& pos, double radius)
    : position(pos), constraint_radius(radius)
{
}

void PositionConstraint::apply(Particle& particle) {
    double distance = particle.getPosition().distanceTo(position);
    if (distance > constraint_radius) {
        Vec2 direction = (particle.getPosition() - position).normalized();
        particle.setPosition(position + direction * constraint_radius);
    }
}

// ==================== DistanceConstraint ====================

DistanceConstraint::DistanceConstraint(Particle* p1, Particle* p2, double distance)
    : particle1(p1), particle2(p2), target_distance(distance)
{
}

void DistanceConstraint::apply(Particle& particle) {
    // 단일 입자에는 적용 불가
}

void DistanceConstraint::apply(ParticleCollection& collection) {
    if (!particle1 || !particle2) return;
    
    Vec2 diff = particle2->getPosition() - particle1->getPosition();
    double current_distance = diff.length();
    
    if (current_distance == 0) return;
    
    Vec2 correction = diff * ((current_distance - target_distance) / current_distance * 0.5);
    
    if (!particle1->isStatic()) {
        particle1->setPosition(particle1->getPosition() + correction);
    }
    if (!particle2->isStatic()) {
        particle2->setPosition(particle2->getPosition() - correction);
    }
}

// ==================== VelocityConstraint ====================

VelocityConstraint::VelocityConstraint(double max_vel)
    : max_velocity(max_vel)
{
}

void VelocityConstraint::apply(Particle& particle) {
    particle.limitSpeed(max_velocity);
}

// ==================== BoundaryConstraint ====================

BoundaryConstraint::BoundaryConstraint(const Rectangle& bounds, bool bounce)
    : boundary(bounds), should_bounce(bounce)
{
}

void BoundaryConstraint::apply(Particle& particle) {
    if (should_bounce) {
        particle.bounceOffBounds(
            boundary.x - boundary.width / 2,
            boundary.y - boundary.height / 2,
            boundary.x + boundary.width / 2,
            boundary.y + boundary.height / 2
        );
    } else {
        particle.constrainToBounds(
            boundary.x - boundary.width / 2,
            boundary.y - boundary.height / 2,
            boundary.x + boundary.width / 2,
            boundary.y + boundary.height / 2
        );
    }
}

// ==================== ElectromagneticForce ====================

Vec2 ElectromagneticForce::coulombForce(const Particle& p1, const Particle& p2, double k) {
    double q1 = p1.getCharge();
    double q2 = p2.getCharge();
    
    if (q1 == 0 || q2 == 0) return Vec2(0, 0);
    
    Vec2 diff = p2.getPosition() - p1.getPosition();
    double distance_squared = diff.lengthSquared();
    
    if (distance_squared < 0.1) distance_squared = 0.1;  // 특이점 방지
    
    double force_magnitude = k * q1 * q2 / distance_squared;
    Vec2 direction = diff.normalized();
    
    return direction * force_magnitude;
}

Vec2 ElectromagneticForce::magneticForce(const Particle& p1, const Particle& p2, 
                                         const Vec2& magnetic_field) {
    // 로렌츠 힘: F = q(v × B)
    double charge = p1.getCharge();
    if (charge == 0) return Vec2(0, 0);
    
    Vec2 velocity = p1.getVelocity();
    // 2D에서 외적은 스칼라
    double cross = velocity.cross(magnetic_field);
    Vec2 force = magnetic_field.perpendicular() * (charge * cross);
    
    return force;
}

void ElectromagneticForce::applyElectricField(ParticleCollection& collection, const Vec2& field) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic() && p.getCharge() != 0) {
            Vec2 force = field * p.getCharge();
            p.applyForce(force);
        }
    }
}

// ==================== FluidSimulator ====================

FluidSimulator::FluidSimulator(double smoothing_radius)
    : smoothing_radius(smoothing_radius),
      rest_density(1000.0),
      stiffness(200.0),
      viscosity(0.1)
{
}

void FluidSimulator::update(ParticleCollection& collection, double dt) {
    computeDensities(collection);
    computePressures(collection);
    applyPressureForces(collection);
    applyViscosityForces(collection);
}

double FluidSimulator::kernelPoly6(double r_squared) const {
    double h_squared = smoothing_radius * smoothing_radius;
    if (r_squared >= h_squared) return 0.0;
    
    double diff = h_squared - r_squared;
    return (315.0 / (64.0 * M_PI * std::pow(smoothing_radius, 9))) * diff * diff * diff;
}

Vec2 FluidSimulator::kernelSpikyGradient(const Vec2& r) const {
    double distance = r.length();
    if (distance >= smoothing_radius || distance == 0) return Vec2(0, 0);
    
    double coeff = -45.0 / (M_PI * std::pow(smoothing_radius, 6));
    double factor = std::pow(smoothing_radius - distance, 2) / distance;
    
    return r * (coeff * factor);
}

double FluidSimulator::kernelViscosityLaplacian(double r) const {
    if (r >= smoothing_radius) return 0.0;
    
    return (45.0 / (M_PI * std::pow(smoothing_radius, 6))) * (smoothing_radius - r);
}

void FluidSimulator::computeDensities(ParticleCollection& collection) {
    auto& particles = collection.getParticles();
    densities.resize(particles.size());
    
    for (size_t i = 0; i < particles.size(); ++i) {
        double density = 0.0;
        
        for (size_t j = 0; j < particles.size(); ++j) {
            Vec2 diff = particles[j].getPosition() - particles[i].getPosition();
            double r_squared = diff.lengthSquared();
            
            density += particles[j].getMass() * kernelPoly6(r_squared);
        }
        
        densities[i] = density;
    }
}

void FluidSimulator::computePressures(ParticleCollection& collection) {
    pressures.resize(densities.size());
    
    for (size_t i = 0; i < densities.size(); ++i) {
        pressures[i] = stiffness * (densities[i] - rest_density);
    }
}

void FluidSimulator::applyPressureForces(ParticleCollection& collection) {
    auto& particles = collection.getParticles();
    
    for (size_t i = 0; i < particles.size(); ++i) {
        Vec2 pressure_force(0, 0);
        
        for (size_t j = 0; j < particles.size(); ++j) {
            if (i == j) continue;
            
            Vec2 diff = particles[j].getPosition() - particles[i].getPosition();
            Vec2 gradient = kernelSpikyGradient(diff);
            
            double pressure_term = (pressures[i] + pressures[j]) / (2.0 * densities[j]);
            pressure_force -= gradient * (particles[j].getMass() * pressure_term);
        }
        
        particles[i].applyForce(pressure_force);
    }
}

void FluidSimulator::applyViscosityForces(ParticleCollection& collection) {
    auto& particles = collection.getParticles();
    
    for (size_t i = 0; i < particles.size(); ++i) {
        Vec2 viscosity_force(0, 0);
        
        for (size_t j = 0; j < particles.size(); ++j) {
            if (i == j) continue;
            
            Vec2 diff = particles[j].getPosition() - particles[i].getPosition();
            double r = diff.length();
            
            Vec2 vel_diff = particles[j].getVelocity() - particles[i].getVelocity();
            double laplacian = kernelViscosityLaplacian(r);
            
            viscosity_force += vel_diff * (particles[j].getMass() * laplacian / densities[j]);
        }
        
        viscosity_force *= viscosity;
        particles[i].applyForce(viscosity_force);
    }
}

// ==================== ParticleInteraction ====================

ParticleInteraction::ParticleInteraction()
    : interaction_radius(50.0)
{
}

void ParticleInteraction::addInteraction(ParticleType type1, ParticleType type2, 
                                        InteractionCallback callback) {
    rules.push_back({type1, type2, callback});
}

void ParticleInteraction::processInteractions(ParticleCollection& collection, double dt) {
    auto& particles = collection.getParticles();
    
    for (const auto& rule : rules) {
        for (size_t i = 0; i < particles.size(); ++i) {
            if (particles[i].getType() != rule.type1) continue;
            
            for (size_t j = i + 1; j < particles.size(); ++j) {
                if (particles[j].getType() != rule.type2) continue;
                
                double distance = particles[i].distanceTo(particles[j]);
                if (distance < interaction_radius) {
                    rule.callback(particles[i], particles[j], dt);
                }
            }
        }
    }
}

// ==================== ForceField ====================

ForceField::ForceField(FieldType type)
    : field_type(type),
      field_strength(10.0),
      field_center(0, 0),
      noise_scale(0.1)
{
}

Vec2 ForceField::getForceAt(const Vec2& position, double time) const {
    switch (field_type) {
        case FieldType::UNIFORM:
            return Vec2(field_strength, 0);
            
        case FieldType::RADIAL: {
            Vec2 diff = position - field_center;
            double distance = diff.length();
            if (distance == 0) return Vec2(0, 0);
            return diff.normalized() * field_strength;
        }
        
        case FieldType::TURBULENT: {
            std::uniform_real_distribution<double> dist(-field_strength, field_strength);
            return Vec2(dist(physics_rng), dist(physics_rng));
        }
        
        case FieldType::PERLIN_NOISE: {
            Vec2 gradient = perlinNoiseGradient(position.x * noise_scale, position.y * noise_scale);
            return gradient * field_strength;
        }
        
        default:
            return Vec2(0, 0);
    }
}

void ForceField::apply(ParticleCollection& collection, double time, double dt) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && !p.isStatic()) {
            Vec2 force = getForceAt(p.getPosition(), time);
            p.applyForce(force);
        }
    }
}

double ForceField::perlinNoise(double x, double y) const {
    // 간단한 펄린 노이즈 근사
    int xi = static_cast<int>(std::floor(x));
    int yi = static_cast<int>(std::floor(y));
    
    double xf = x - xi;
    double yf = y - yi;
    
    // 코너 값 계산 (해시 기반)
    auto hash = [](int x, int y) -> double {
        int n = x + y * 57;
        n = (n << 13) ^ n;
        return (1.0 - ((n * (n * n * 15731 + 789221) + 1376312589) & 0x7fffffff) / 1073741824.0);
    };
    
    double c00 = hash(xi, yi);
    double c10 = hash(xi + 1, yi);
    double c01 = hash(xi, yi + 1);
    double c11 = hash(xi + 1, yi + 1);
    
    // 보간
    double sx = xf * xf * (3.0 - 2.0 * xf);
    double sy = yf * yf * (3.0 - 2.0 * yf);
    
    double nx0 = c00 * (1 - sx) + c10 * sx;
    double nx1 = c01 * (1 - sx) + c11 * sx;
    
    return nx0 * (1 - sy) + nx1 * sy;
}

Vec2 ForceField::perlinNoiseGradient(double x, double y) const {
    double epsilon = 0.01;
    double dx = (perlinNoise(x + epsilon, y) - perlinNoise(x - epsilon, y)) / (2.0 * epsilon);
    double dy = (perlinNoise(x, y + epsilon) - perlinNoise(x, y - epsilon)) / (2.0 * epsilon);
    return Vec2(dx, dy);
}

// ==================== ParticleLifecycleManager ====================

ParticleLifecycleManager::ParticleLifecycleManager()
    : fade_out_enabled(false),
      fade_out_duration(1.0),
      color_transition_enabled(false),
      start_color(Color::White()),
      end_color(Color::Black()),
      size_transition_enabled(false),
      start_size(5.0),
      end_size(0.1)
{
}

void ParticleLifecycleManager::update(ParticleCollection& collection, double dt) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && p.getLifetime() > 0) {
            updateParticleLifecycle(p, dt);
        }
    }
}

void ParticleLifecycleManager::setColorTransition(const Color& start, const Color& end) {
    start_color = start;
    end_color = end;
}

void ParticleLifecycleManager::updateParticleLifecycle(Particle& particle, double dt) {
    double lifetime = particle.getLifetime();
    double age = particle.getAge();
    
    if (lifetime <= 0) return;
    
    double life_ratio = age / lifetime;
    
    // 페이드 아웃
    if (fade_out_enabled && life_ratio > (1.0 - fade_out_duration / lifetime)) {
        double fade = 1.0 - ((age - (lifetime - fade_out_duration)) / fade_out_duration);
        Color c = particle.getColor();
        c.a = static_cast<unsigned char>(255 * std::max(0.0, fade));
        particle.setColor(c);
    }
    
    // 색상 전환
    if (color_transition_enabled) {
        Color c = start_color.lerp(end_color, life_ratio);
        particle.setColor(c);
    }
    
    // 크기 전환
    if (size_transition_enabled) {
        double size = start_size + (end_size - start_size) * life_ratio;
        particle.setRadius(size);
    }
}

// ==================== ParticleGroup ====================

ParticleGroup::ParticleGroup() {
}

void ParticleGroup::addParticle(Particle* particle) {
    particles.push_back(particle);
}

void ParticleGroup::removeParticle(Particle* particle) {
    particles.erase(std::remove(particles.begin(), particles.end(), particle), particles.end());
}

void ParticleGroup::clear() {
    particles.clear();
}

void ParticleGroup::translate(const Vec2& offset) {
    for (Particle* p : particles) {
        p->setPosition(p->getPosition() + offset);
    }
}

void ParticleGroup::rotate(double angle, const Vec2& pivot) {
    for (Particle* p : particles) {
        Vec2 pos = PhysicsUtils::rotateAround(p->getPosition(), pivot, angle);
        p->setPosition(pos);
        
        Vec2 vel = p->getVelocity().rotate(angle);
        p->setVelocity(vel);
    }
}

void ParticleGroup::scale(double factor, const Vec2& center) {
    for (Particle* p : particles) {
        Vec2 diff = p->getPosition() - center;
        p->setPosition(center + diff * factor);
    }
}

Vec2 ParticleGroup::getCenterOfMass() const {
    Vec2 center(0, 0);
    double total_mass = 0;
    
    for (const Particle* p : particles) {
        center += p->getPosition() * p->getMass();
        total_mass += p->getMass();
    }
    
    if (total_mass > 0) {
        center = center / total_mass;
    }
    
    return center;
}

Vec2 ParticleGroup::getAverageVelocity() const {
    Vec2 avg(0, 0);
    
    for (const Particle* p : particles) {
        avg += p->getVelocity();
    }
    
    if (!particles.empty()) {
        avg = avg / static_cast<double>(particles.size());
    }
    
    return avg;
}

double ParticleGroup::getTotalMass() const {
    double mass = 0;
    for (const Particle* p : particles) {
        mass += p->getMass();
    }
    return mass;
}

void ParticleGroup::applyForceToAll(const Vec2& force) {
    for (Particle* p : particles) {
        p->applyForce(force);
    }
}

void ParticleGroup::applyImpulseToAll(const Vec2& impulse) {
    for (Particle* p : particles) {
        p->applyImpulse(impulse);
    }
}

// ==================== ParticleEffect ====================

ParticleEffect::ParticleEffect(EffectType type)
    : type(type),
      effect_duration(1.0),
      particle_count(100),
      effect_intensity(1.0),
      elapsed_time(0.0),
      is_active(false),
      effect_position(0, 0)
{
}

void ParticleEffect::trigger(const Vec2& position, ParticleCollection& collection) {
    effect_position = position;
    is_active = true;
    elapsed_time = 0.0;
    
    switch (type) {
        case EffectType::EXPLOSION:
            createExplosion(position, collection);
            break;
        case EffectType::FOUNTAIN:
            createFountain(position, collection);
            break;
        case EffectType::SMOKE:
            createSmoke(position, collection);
            break;
        case EffectType::FIRE:
            createFire(position, collection);
            break;
        default:
            break;
    }
}

void ParticleEffect::update(ParticleCollection& collection, double dt) {
    if (!is_active) return;
    
    elapsed_time += dt;
    if (elapsed_time >= effect_duration) {
        is_active = false;
    }
}

void ParticleEffect::createExplosion(const Vec2& position, ParticleCollection& collection) {
    std::uniform_real_distribution<double> speed_dist(50, 200);
    std::uniform_real_distribution<double> angle_dist(0, 2 * M_PI);
    
    for (int i = 0; i < particle_count; ++i) {
        double angle = angle_dist(physics_rng);
        double speed = speed_dist(physics_rng) * effect_intensity;
        
        Vec2 velocity = Vec2::fromAngle(angle) * speed;
        Particle p(position, velocity, 1.0, 2.0);
        p.setLifetime(effect_duration);
        p.setColor(Color::fromHSV(angle_dist(physics_rng) * 180 / M_PI, 1.0, 1.0));
        
        collection.addParticle(std::move(p));
    }
}

void ParticleEffect::createFountain(const Vec2& position, ParticleCollection& collection) {
    std::uniform_real_distribution<double> speed_dist(100, 150);
    std::uniform_real_distribution<double> angle_dist(-M_PI / 6, M_PI / 6);
    
    for (int i = 0; i < particle_count / 10; ++i) {
        double angle = -M_PI / 2 + angle_dist(physics_rng);
        double speed = speed_dist(physics_rng) * effect_intensity;
        
        Vec2 velocity = Vec2::fromAngle(angle) * speed;
        Particle p(position, velocity, 1.0, 3.0);
        p.setLifetime(2.0);
        p.setColor(Color::Blue());
        
        collection.addParticle(std::move(p));
    }
}

void ParticleEffect::createSmoke(const Vec2& position, ParticleCollection& collection) {
    std::uniform_real_distribution<double> offset_dist(-10, 10);
    std::uniform_real_distribution<double> speed_dist(10, 30);
    
    for (int i = 0; i < particle_count / 20; ++i) {
        Vec2 pos = position + Vec2(offset_dist(physics_rng), offset_dist(physics_rng));
        Vec2 velocity(offset_dist(physics_rng), -speed_dist(physics_rng));
        
        Particle p(pos, velocity, 0.5, 5.0);
        p.setLifetime(3.0);
        p.setColor(Color(128, 128, 128, 200));
        
        collection.addParticle(std::move(p));
    }
}

void ParticleEffect::createFire(const Vec2& position, ParticleCollection& collection) {
    std::uniform_real_distribution<double> offset_dist(-5, 5);
    std::uniform_real_distribution<double> speed_dist(20, 50);
    std::uniform_real_distribution<double> hue_dist(0, 60);
    
    for (int i = 0; i < particle_count / 10; ++i) {
        Vec2 pos = position + Vec2(offset_dist(physics_rng), 0);
        Vec2 velocity(offset_dist(physics_rng), -speed_dist(physics_rng));
        
        Particle p(pos, velocity, 0.3, 3.0);
        p.setLifetime(1.0);
        p.setColor(Color::fromHSV(hue_dist(physics_rng), 1.0, 1.0));
        
        collection.addParticle(std::move(p));
    }
}

// ==================== PhysicsUtils ====================

double PhysicsUtils::computeKineticEnergy(const ParticleCollection& collection) {
    double energy = 0.0;
    for (const auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            energy += p.getKineticEnergy();
        }
    }
    return energy;
}

double PhysicsUtils::computePotentialEnergy(const ParticleCollection& collection, const Vec2& gravity) {
    double energy = 0.0;
    double g_magnitude = gravity.length();
    
    for (const auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            energy += p.getPotentialEnergy(g_magnitude, 0.0);
        }
    }
    return energy;
}

double PhysicsUtils::computeTotalEnergy(const ParticleCollection& collection, const Vec2& gravity) {
    return computeKineticEnergy(collection) + computePotentialEnergy(collection, gravity);
}

Vec2 PhysicsUtils::computeTotalMomentum(const ParticleCollection& collection) {
    Vec2 momentum(0, 0);
    for (const auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            momentum += p.getVelocity() * p.getMass();
        }
    }
    return momentum;
}

Vec2 PhysicsUtils::computeAngularMomentum(const ParticleCollection& collection, const Vec2& pivot) {
    // 2D에서 각운동량은 스칼라지만 Vec2로 반환 (z 성분만 사용)
    double L = 0.0;
    for (const auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            Vec2 r = p.getPosition() - pivot;
            Vec2 v = p.getVelocity();
            L += p.getMass() * r.cross(v);
        }
    }
    return Vec2(0, L);
}

Vec2 PhysicsUtils::computeCenterOfMass(const ParticleCollection& collection) {
    return collection.getCenterOfMass();
}

bool PhysicsUtils::checkCollision(const Particle& p1, const Particle& p2) {
    return p1.intersects(p2);
}

Vec2 PhysicsUtils::computeCollisionNormal(const Particle& p1, const Particle& p2) {
    Vec2 diff = p2.getPosition() - p1.getPosition();
    return diff.normalized();
}

void PhysicsUtils::resolveCollision(Particle& p1, Particle& p2, double restitution) {
    Vec2 normal = computeCollisionNormal(p1, p2);
    Vec2 relative_velocity = p2.getVelocity() - p1.getVelocity();
    double velocity_along_normal = relative_velocity.dot(normal);
    
    if (velocity_along_normal > 0) return;
    
    double impulse = -(1 + restitution) * velocity_along_normal;
    impulse /= (p1.getInverseMass() + p2.getInverseMass());
    
    Vec2 impulse_vector = normal * impulse;
    
    if (!p1.isStatic()) {
        p1.applyImpulse(impulse_vector * -1.0);
    }
    if (!p2.isStatic()) {
        p2.applyImpulse(impulse_vector);
    }
}

Vec2 PhysicsUtils::getDirection(const Particle& from, const Particle& to) {
    return (to.getPosition() - from.getPosition()).normalized();
}

double PhysicsUtils::getDistance(const Particle& p1, const Particle& p2) {
    return p1.distanceTo(p2);
}

Vec2 PhysicsUtils::velocityAfterCollision(const Particle& p1, const Particle& p2, const Vec2& normal) {
    Vec2 relative_velocity = p2.getVelocity() - p1.getVelocity();
    double velocity_along_normal = relative_velocity.dot(normal);
    
    double e = (p1.getRestitution() + p2.getRestitution()) * 0.5;
    double impulse = -(1 + e) * velocity_along_normal;
    impulse /= (p1.getInverseMass() + p2.getInverseMass());
    
    return p1.getVelocity() - normal * (impulse * p1.getInverseMass());
}

Vec2 PhysicsUtils::reflect(const Vec2& velocity, const Vec2& normal) {
    return velocity.reflect(normal);
}

Vec2 PhysicsUtils::rotateAround(const Vec2& point, const Vec2& pivot, double angle) {
    Vec2 relative = point - pivot;
    Vec2 rotated = relative.rotate(angle);
    return pivot + rotated;
}

// ==================== VectorFieldVisualizer ====================

VectorFieldVisualizer::VectorFieldVisualizer(int grid_width, int grid_height, double cell_size)
    : width(grid_width), height(grid_height), cell_size(cell_size)
{
    grid.resize(height);
    for (int y = 0; y < height; ++y) {
        grid[y].resize(width);
        for (int x = 0; x < width; ++x) {
            grid[y][x].position = Vec2(x * cell_size, y * cell_size);
        }
    }
}

void VectorFieldVisualizer::update(const ForceField& field, double time) {
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            Vec2 force = field.getForceAt(grid[y][x].position, time);
            grid[y][x].vector = force;
            grid[y][x].magnitude = force.length();
        }
    }
}

void VectorFieldVisualizer::sample(const std::function<Vec2(const Vec2&)>& field_function) {
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            Vec2 force = field_function(grid[y][x].position);
            grid[y][x].vector = force;
            grid[y][x].magnitude = force.length();
        }
    }
}