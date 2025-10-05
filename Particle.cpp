#include "Particle.h"
#include <iostream>
#include <sstream>
#include <random>
#include <ctime>

// 정적 변수 초기화
unsigned int Particle::next_id = 0;

// 랜덤 생성기
static std::mt19937 rng(static_cast<unsigned int>(std::time(nullptr)));

// ==================== Particle 클래스 구현 ====================

Particle::Particle()
    : position(0, 0),
      velocity(0, 0),
      acceleration(0, 0),
      accumulated_force(0, 0),
      mass(1.0),
      inverse_mass(1.0),
      radius(5.0),
      restitution(0.8),
      friction(0.1),
      drag(0.01),
      type(ParticleType::NORMAL),
      color(Color::White()),
      lifetime(-1.0),
      age(0.0),
      charge(0.0),
      max_trail_length(0),
      previous_position(0, 0),
      id(next_id++)
{
    flags = ParticleFlags();
}

Particle::Particle(const Vec2& pos, const Vec2& vel, double m, double r)
    : position(pos),
      velocity(vel),
      acceleration(0, 0),
      accumulated_force(0, 0),
      mass(m),
      inverse_mass(m > 0 ? 1.0 / m : 0.0),
      radius(r),
      restitution(0.8),
      friction(0.1),
      drag(0.01),
      type(ParticleType::NORMAL),
      color(Color::White()),
      lifetime(-1.0),
      age(0.0),
      charge(0.0),
      max_trail_length(0),
      previous_position(pos),
      id(next_id++)
{
    flags = ParticleFlags();
}

Particle::Particle(double x, double y, double vx, double vy, double m, double r)
    : Particle(Vec2(x, y), Vec2(vx, vy), m, r)
{
}

Particle::Particle(const Particle& other)
    : position(other.position),
      velocity(other.velocity),
      acceleration(other.acceleration),
      accumulated_force(other.accumulated_force),
      mass(other.mass),
      inverse_mass(other.inverse_mass),
      radius(other.radius),
      restitution(other.restitution),
      friction(other.friction),
      drag(other.drag),
      type(other.type),
      color(other.color),
      flags(other.flags),
      lifetime(other.lifetime),
      age(other.age),
      charge(other.charge),
      trail_positions(other.trail_positions),
      max_trail_length(other.max_trail_length),
      previous_position(other.previous_position),
      id(next_id++)
{
}

Particle& Particle::operator=(const Particle& other) {
    if (this != &other) {
        position = other.position;
        velocity = other.velocity;
        acceleration = other.acceleration;
        accumulated_force = other.accumulated_force;
        mass = other.mass;
        inverse_mass = other.inverse_mass;
        radius = other.radius;
        restitution = other.restitution;
        friction = other.friction;
        drag = other.drag;
        type = other.type;
        color = other.color;
        flags = other.flags;
        lifetime = other.lifetime;
        age = other.age;
        charge = other.charge;
        trail_positions = other.trail_positions;
        max_trail_length = other.max_trail_length;
        previous_position = other.previous_position;
        // id는 복사하지 않음 (고유해야 함)
    }
    return *this;
}

Particle::Particle(Particle&& other) noexcept
    : position(std::move(other.position)),
      velocity(std::move(other.velocity)),
      acceleration(std::move(other.acceleration)),
      accumulated_force(std::move(other.accumulated_force)),
      mass(other.mass),
      inverse_mass(other.inverse_mass),
      radius(other.radius),
      restitution(other.restitution),
      friction(other.friction),
      drag(other.drag),
      type(other.type),
      color(other.color),
      flags(other.flags),
      lifetime(other.lifetime),
      age(other.age),
      charge(other.charge),
      trail_positions(std::move(other.trail_positions)),
      max_trail_length(other.max_trail_length),
      previous_position(std::move(other.previous_position)),
      id(other.id)
{
}

Particle& Particle::operator=(Particle&& other) noexcept {
    if (this != &other) {
        position = std::move(other.position);
        velocity = std::move(other.velocity);
        acceleration = std::move(other.acceleration);
        accumulated_force = std::move(other.accumulated_force);
        mass = other.mass;
        inverse_mass = other.inverse_mass;
        radius = other.radius;
        restitution = other.restitution;
        friction = other.friction;
        drag = other.drag;
        type = other.type;
        color = other.color;
        flags = other.flags;
        lifetime = other.lifetime;
        age = other.age;
        charge = other.charge;
        trail_positions = std::move(other.trail_positions);
        max_trail_length = other.max_trail_length;
        previous_position = std::move(other.previous_position);
        id = other.id;
    }
    return *this;
}

Particle::~Particle() {
}

void Particle::setPosition(const Vec2& pos) {
    position = pos;
}

void Particle::setPosition(double x, double y) {
    position = Vec2(x, y);
}

void Particle::setVelocity(const Vec2& vel) {
    velocity = vel;
}

void Particle::setVelocity(double vx, double vy) {
    velocity = Vec2(vx, vy);
}

void Particle::setAcceleration(const Vec2& acc) {
    acceleration = acc;
}

void Particle::addAcceleration(const Vec2& acc) {
    acceleration += acc;
}

void Particle::clearAcceleration() {
    acceleration = Vec2(0, 0);
}

void Particle::applyForce(const Vec2& force) {
    accumulated_force += force;
}

void Particle::applyImpulse(const Vec2& impulse) {
    if (!flags.is_static && mass > 0) {
        velocity += impulse * inverse_mass;
    }
}

void Particle::clearForces() {
    accumulated_force = Vec2(0, 0);
}

void Particle::setMass(double m) {
    if (m <= 0) {
        mass = 0.001;  // 최소 질량
        inverse_mass = 1000.0;
    } else {
        mass = m;
        inverse_mass = 1.0 / m;
    }
}

void Particle::setRadius(double r) {
    radius = std::max(0.1, r);  // 최소 반지름
}

void Particle::setRestitution(double e) {
    restitution = std::max(0.0, std::min(1.0, e));
}

void Particle::setFriction(double f) {
    friction = std::max(0.0, f);
}

void Particle::setDrag(double d) {
    drag = std::max(0.0, d);
}

void Particle::setType(ParticleType t) {
    type = t;
    setColorFromType();
    
    // 타입에 따른 속성 조정
    switch (type) {
        case ParticleType::HEAVY:
            setMass(mass * 3.0);
            break;
        case ParticleType::LIGHT:
            setMass(mass * 0.3);
            break;
        case ParticleType::STATIC:
            flags.is_static = true;
            break;
        case ParticleType::BOUNCY:
            setRestitution(0.95);
            break;
        case ParticleType::STICKY:
            setRestitution(0.1);
            setFriction(friction * 5.0);
            break;
        default:
            break;
    }
}

void Particle::setColor(const Color& c) {
    color = c;
}

void Particle::setColorFromVelocity(double max_speed) {
    double speed = velocity.length();
    double normalized_speed = std::min(speed / max_speed, 1.0);
    
    // 속도에 따라 파란색 -> 초록색 -> 빨간색
    double hue = (1.0 - normalized_speed) * 240.0;  // 240 (blue) to 0 (red)
    color = Color::fromHSV(hue, 1.0, 1.0);
}

void Particle::setColorFromType() {
    switch (type) {
        case ParticleType::NORMAL:
            color = Color::White();
            break;
        case ParticleType::HEAVY:
            color = Color(150, 150, 150);  // Gray
            break;
        case ParticleType::LIGHT:
            color = Color(200, 200, 255);  // Light blue
            break;
        case ParticleType::CHARGED_POSITIVE:
            color = Color::Red();
            break;
        case ParticleType::CHARGED_NEGATIVE:
            color = Color::Blue();
            break;
        case ParticleType::STATIC:
            color = Color(100, 100, 100);  // Dark gray
            break;
        case ParticleType::BOUNCY:
            color = Color::Yellow();
            break;
        case ParticleType::STICKY:
            color = Color(139, 69, 19);  // Brown
            break;
    }
}

void Particle::update(double dt) {
    if (!flags.is_alive || flags.is_frozen || flags.is_static) {
        return;
    }
    
    // 나이 증가
    age += dt;
    
    // 수명 체크
    if (hasExpired()) {
        flags.is_alive = false;
        return;
    }
    
    // 힘으로부터 가속도 계산
    if (mass > 0) {
        acceleration = accumulated_force * inverse_mass;
    }
    
    // 공기 저항 적용
    applyDrag(dt);
    
    // 적분
    integrate(dt);
    
    // 힘 초기화
    clearForces();
    
    // 트레일 업데이트
    if (flags.has_trail) {
        updateTrail();
    }
    
    // 색상 업데이트 (속도 기반)
    if (type == ParticleType::NORMAL) {
        setColorFromVelocity(500.0);
    }
}

void Particle::integrate(double dt) {
    verletIntegrate(dt);
}

void Particle::verletIntegrate(double dt) {
    if (flags.is_static) return;
    
    Vec2 new_position = position + velocity * dt + acceleration * (dt * dt * 0.5);
    Vec2 new_velocity = (new_position - previous_position) / dt;
    
    previous_position = position;
    position = new_position;
    velocity = new_velocity;
}

void Particle::eulerIntegrate(double dt) {
    if (flags.is_static) return;
    
    previous_position = position;
    velocity += acceleration * dt;
    position += velocity * dt;
}

void Particle::rk4Integrate(double dt) {
    if (flags.is_static) return;
    
    // RK4 방법: 더 정확하지만 계산량 많음
    Vec2 k1_vel = acceleration;
    Vec2 k1_pos = velocity;
    
    Vec2 k2_vel = computeRK4Acceleration(position + k1_pos * (dt * 0.5), 
                                          velocity + k1_vel * (dt * 0.5), dt * 0.5);
    Vec2 k2_pos = velocity + k1_vel * (dt * 0.5);
    
    Vec2 k3_vel = computeRK4Acceleration(position + k2_pos * (dt * 0.5), 
                                          velocity + k2_vel * (dt * 0.5), dt * 0.5);
    Vec2 k3_pos = velocity + k2_vel * (dt * 0.5);
    
    Vec2 k4_vel = computeRK4Acceleration(position + k3_pos * dt, 
                                          velocity + k3_vel * dt, dt);
    Vec2 k4_pos = velocity + k3_vel * dt;
    
    previous_position = position;
    velocity += (k1_vel + k2_vel * 2.0 + k3_vel * 2.0 + k4_vel) * (dt / 6.0);
    position += (k1_pos + k2_pos * 2.0 + k3_pos * 2.0 + k4_pos) * (dt / 6.0);
}

Vec2 Particle::computeRK4Acceleration(const Vec2& pos, const Vec2& vel, double dt) {
    // 현재 가속도를 반환 (실제로는 더 복잡한 계산 가능)
    return acceleration;
}

void Particle::applyDrag(double dt) {
    if (drag > 0) {
        double speed = velocity.length();
        if (speed > 0) {
            Vec2 drag_force = velocity.normalized() * (-drag * speed * speed);
            applyForce(drag_force);
        }
    }
}

bool Particle::intersects(const Particle& other) const {
    double dist_squared = position.distanceSquaredTo(other.position);
    double radii_sum = radius + other.radius;
    return dist_squared < (radii_sum * radii_sum);
}

double Particle::distanceTo(const Particle& other) const {
    return position.distanceTo(other.position);
}

double Particle::distanceSquaredTo(const Particle& other) const {
    return position.distanceSquaredTo(other.position);
}

bool Particle::isInBounds(double min_x, double min_y, double max_x, double max_y) const {
    return position.x >= min_x && position.x <= max_x &&
           position.y >= min_y && position.y <= max_y;
}

void Particle::constrainToBounds(double min_x, double min_y, double max_x, double max_y) {
    if (position.x - radius < min_x) position.x = min_x + radius;
    if (position.x + radius > max_x) position.x = max_x - radius;
    if (position.y - radius < min_y) position.y = min_y + radius;
    if (position.y + radius > max_y) position.y = max_y - radius;
}

void Particle::bounceOffBounds(double min_x, double min_y, double max_x, double max_y) {
    bool bounced = false;
    
    if (position.x - radius < min_x) {
        position.x = min_x + radius;
        velocity.x = -velocity.x * restitution;
        bounced = true;
    } else if (position.x + radius > max_x) {
        position.x = max_x - radius;
        velocity.x = -velocity.x * restitution;
        bounced = true;
    }
    
    if (position.y - radius < min_y) {
        position.y = min_y + radius;
        velocity.y = -velocity.y * restitution;
        bounced = true;
    } else if (position.y + radius > max_y) {
        position.y = max_y - radius;
        velocity.y = -velocity.y * restitution;
        bounced = true;
    }
    
    flags.is_colliding = bounced;
}

double Particle::getKineticEnergy() const {
    return 0.5 * mass * velocity.lengthSquared();
}

double Particle::getPotentialEnergy(double gravity, double ground_level) const {
    return mass * gravity * (position.y - ground_level);
}

double Particle::getTotalEnergy(double gravity, double ground_level) const {
    return getKineticEnergy() + getPotentialEnergy(gravity, ground_level);
}

double Particle::getMomentum() const {
    return mass * velocity.length();
}

void Particle::stop() {
    velocity = Vec2(0, 0);
    acceleration = Vec2(0, 0);
    clearForces();
}

void Particle::reverse() {
    velocity = velocity * -1.0;
}

void Particle::randomizeVelocity(double max_speed) {
    std::uniform_real_distribution<double> dist(-max_speed, max_speed);
    velocity = Vec2(dist(rng), dist(rng));
}

void Particle::limitSpeed(double max_speed) {
    double speed = velocity.length();
    if (speed > max_speed) {
        velocity = (velocity / speed) * max_speed;
    }
}

void Particle::addNoise(double amount) {
    std::uniform_real_distribution<double> dist(-amount, amount);
    velocity += Vec2(dist(rng), dist(rng));
}

void Particle::setLifetime(double lt) {
    lifetime = lt;
}

void Particle::setCharge(double q) {
    charge = q;
    if (q > 0) {
        type = ParticleType::CHARGED_POSITIVE;
    } else if (q < 0) {
        type = ParticleType::CHARGED_NEGATIVE;
    }
    setColorFromType();
}

void Particle::enableTrail(size_t trail_length) {
    flags.has_trail = true;
    max_trail_length = trail_length;
    trail_positions.clear();
    trail_positions.reserve(trail_length);
}

void Particle::disableTrail() {
    flags.has_trail = false;
    trail_positions.clear();
}

void Particle::updateTrail() {
    trail_positions.push_back(position);
    if (trail_positions.size() > max_trail_length) {
        trail_positions.erase(trail_positions.begin());
    }
}

void Particle::updateColor() {
    if (flags.is_selected) {
        color = Color::Yellow();
    } else if (flags.is_colliding) {
        color = Color::Red();
    } else {
        setColorFromType();
    }
}

void Particle::printInfo() const {
    std::cout << toString() << std::endl;
}

std::string Particle::toString() const {
    std::ostringstream oss;
    oss << "Particle #" << id << ": "
        << "pos=(" << position.x << "," << position.y << "), "
        << "vel=(" << velocity.x << "," << velocity.y << "), "
        << "mass=" << mass << ", "
        << "radius=" << radius << ", "
        << "alive=" << flags.is_alive;
    return oss.str();
}

// ==================== ParticleCollection 클래스 구현 ====================

ParticleCollection::ParticleCollection() {
    particles.reserve(1000);
}

ParticleCollection::~ParticleCollection() {
    clear();
}

void ParticleCollection::addParticle(const Particle& particle) {
    particles.push_back(particle);
}

void ParticleCollection::addParticle(Particle&& particle) {
    particles.push_back(std::move(particle));
}

void ParticleCollection::removeParticle(unsigned int id) {
    particles.erase(
        std::remove_if(particles.begin(), particles.end(),
                      [id](const Particle& p) { return p.getId() == id; }),
        particles.end()
    );
}

void ParticleCollection::removeDeadParticles() {
    particles.erase(
        std::remove_if(particles.begin(), particles.end(),
                      [](const Particle& p) { return !p.isAlive(); }),
        particles.end()
    );
}

void ParticleCollection::clear() {
    particles.clear();
}

Particle* ParticleCollection::getParticle(unsigned int id) {
    for (auto& p : particles) {
        if (p.getId() == id) {
            return &p;
        }
    }
    return nullptr;
}

const Particle* ParticleCollection::getParticle(unsigned int id) const {
    for (const auto& p : particles) {
        if (p.getId() == id) {
            return &p;
        }
    }
    return nullptr;
}

void ParticleCollection::createParticles(size_t count, const Vec2& center, double spread) {
    std::uniform_real_distribution<double> pos_dist(-spread, spread);
    std::uniform_real_distribution<double> vel_dist(-50, 50);
    std::uniform_real_distribution<double> mass_dist(0.5, 2.0);
    std::uniform_real_distribution<double> radius_dist(2.0, 5.0);
    
    for (size_t i = 0; i < count; ++i) {
        Vec2 pos = center + Vec2(pos_dist(rng), pos_dist(rng));
        Vec2 vel(vel_dist(rng), vel_dist(rng));
        double mass = mass_dist(rng);
        double radius = radius_dist(rng);
        
        addParticle(Particle(pos, vel, mass, radius));
    }
}

void ParticleCollection::createGrid(size_t rows, size_t cols, const Vec2& start, double spacing) {
    for (size_t row = 0; row < rows; ++row) {
        for (size_t col = 0; col < cols; ++col) {
            Vec2 pos = start + Vec2(col * spacing, row * spacing);
            addParticle(Particle(pos, Vec2(0, 0), 1.0, 3.0));
        }
    }
}

void ParticleCollection::createCircle(size_t count, const Vec2& center, double radius) {
    double angle_step = 2.0 * M_PI / count;
    
    for (size_t i = 0; i < count; ++i) {
        double angle = i * angle_step;
        Vec2 pos = center + Vec2(std::cos(angle), std::sin(angle)) * radius;
        addParticle(Particle(pos, Vec2(0, 0), 1.0, 3.0));
    }
}

void ParticleCollection::createExplosion(size_t count, const Vec2& center, double speed) {
    double angle_step = 2.0 * M_PI / count;
    std::uniform_real_distribution<double> speed_dist(speed * 0.5, speed * 1.5);
    
    for (size_t i = 0; i < count; ++i) {
        double angle = i * angle_step;
        double particle_speed = speed_dist(rng);
        Vec2 vel = Vec2::fromAngle(angle) * particle_speed;
        addParticle(Particle(center, vel, 1.0, 3.0));
    }
}

void ParticleCollection::updateAll(double dt) {
    for (auto& p : particles) {
        p.update(dt);
    }
}

void ParticleCollection::integrateAll(double dt) {
    for (auto& p : particles) {
        p.integrate(dt);
    }
}

size_t ParticleCollection::countAlive() const {
    return std::count_if(particles.begin(), particles.end(),
                        [](const Particle& p) { return p.isAlive(); });
}

size_t ParticleCollection::countByType(ParticleType type) const {
    return std::count_if(particles.begin(), particles.end(),
                        [type](const Particle& p) { return p.getType() == type; });
}

double ParticleCollection::getTotalMass() const {
    double total = 0.0;
    for (const auto& p : particles) {
        if (p.isAlive()) {
            total += p.getMass();
        }
    }
    return total;
}

double ParticleCollection::getTotalKineticEnergy() const {
    double total = 0.0;
    for (const auto& p : particles) {
        if (p.isAlive()) {
            total += p.getKineticEnergy();
        }
    }
    return total;
}

Vec2 ParticleCollection::getCenterOfMass() const {
    Vec2 center(0, 0);
    double total_mass = 0.0;
    
    for (const auto& p : particles) {
        if (p.isAlive()) {
            center += p.getPosition() * p.getMass();
            total_mass += p.getMass();
        }
    }
    
    if (total_mass > 0) {
        center = center / total_mass;
    }
    
    return center;
}

Vec2 ParticleCollection::getAverageVelocity() const {
    Vec2 avg_vel(0, 0);
    size_t count = 0;
    
    for (const auto& p : particles) {
        if (p.isAlive()) {
            avg_vel += p.getVelocity();
            ++count;
        }
    }
    
    if (count > 0) {
        avg_vel = avg_vel / static_cast<double>(count);
    }
    
    return avg_vel;
}

void ParticleCollection::selectInRadius(const Vec2& center, double radius) {
    double radius_squared = radius * radius;
    for (auto& p : particles) {
        if (p.getPosition().distanceSquaredTo(center) < radius_squared) {
            p.setSelected(true);
        }
    }
}

void ParticleCollection::deselectAll() {
    for (auto& p : particles) {
        p.setSelected(false);
    }
}

std::vector<Particle*> ParticleCollection::getSelected() {
    std::vector<Particle*> selected;
    for (auto& p : particles) {
        if (p.isSelected()) {
            selected.push_back(&p);
        }
    }
    return selected;
}

std::vector<Particle*> ParticleCollection::getParticlesInRadius(const Vec2& center, double radius) {
    std::vector<Particle*> result;
    double radius_squared = radius * radius;
    
    for (auto& p : particles) {
        if (p.isAlive() && p.getPosition().distanceSquaredTo(center) < radius_squared) {
            result.push_back(&p);
        }
    }
    
    return result;
}

std::vector<Particle*> ParticleCollection::getParticlesInBox(const Vec2& min, const Vec2& max) {
    std::vector<Particle*> result;
    
    for (auto& p : particles) {
        if (p.isAlive() && p.isInBounds(min.x, min.y, max.x, max.y)) {
            result.push_back(&p);
        }
    }
    
    return result;
}

std::vector<Particle*> ParticleCollection::getParticlesByType(ParticleType type) {
    std::vector<Particle*> result;
    
    for (auto& p : particles) {
        if (p.isAlive() && p.getType() == type) {
            result.push_back(&p);
        }
    }
    
    return result;
}

void ParticleCollection::compactParticles() {
    removeDeadParticles();
    particles.shrink_to_fit();
}

// ==================== ParticleEmitter 클래스 구현 ====================

ParticleEmitter::ParticleEmitter()
    : position(0, 0),
      emission_rate(10.0),
      accumulated_time(0.0),
      particle_lifetime(-1.0),
      particle_speed_min(50.0),
      particle_speed_max(100.0),
      particle_mass_min(0.5),
      particle_mass_max(1.5),
      particle_radius_min(2.0),
      particle_radius_max(5.0),
      emission_angle(0.0),
      emission_spread(M_PI * 2.0),
      particle_type(ParticleType::NORMAL),
      particle_color(Color::White()),
      is_active(true)
{
}

ParticleEmitter::ParticleEmitter(const Vec2& pos, double rate)
    : ParticleEmitter()
{
    position = pos;
    emission_rate = rate;
}

void ParticleEmitter::update(double dt, ParticleCollection& collection) {
    if (!is_active) return;
    
    accumulated_time += dt;
    double emission_interval = 1.0 / emission_rate;
    
    while (accumulated_time >= emission_interval) {
        emitParticles(1, collection);
        accumulated_time -= emission_interval;
    }
}

void ParticleEmitter::emitParticles(size_t count, ParticleCollection& collection) {
    for (size_t i = 0; i < count; ++i) {
        collection.addParticle(createParticle());
    }
}

Particle ParticleEmitter::createParticle() const {
    double speed = randomInRange(particle_speed_min, particle_speed_max);
    Vec2 direction = randomDirection();
    Vec2 velocity = direction * speed;
    
    double mass = randomInRange(particle_mass_min, particle_mass_max);
    double radius = randomInRange(particle_radius_min, particle_radius_max);
    
    Particle p(position, velocity, mass, radius);
    p.setType(particle_type);
    p.setColor(particle_color);
    p.setLifetime(particle_lifetime);
    
    return p;
}

double ParticleEmitter::randomInRange(double min, double max) const {
    std::uniform_real_distribution<double> dist(min, max);
    return dist(rng);
}

Vec2 ParticleEmitter::randomDirection() const {
    std::uniform_real_distribution<double> angle_dist(
        emission_angle - emission_spread / 2.0,
        emission_angle + emission_spread / 2.0
    );
    double angle = angle_dist(rng);
    return Vec2::fromAngle(angle);
}

void ParticleEmitter::reset() {
    accumulated_time = 0.0;
}