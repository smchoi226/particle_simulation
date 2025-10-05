#ifndef PARTICLE_H
#define PARTICLE_H

#include <vector>
#include <cmath>
#include <memory>
#include <algorithm>

// 2D 벡터 구조체
struct Vec2 {
    double x, y;
    
    Vec2() : x(0), y(0) {}
    Vec2(double x, double y) : x(x), y(y) {}
    
    Vec2 operator+(const Vec2& other) const {
        return Vec2(x + other.x, y + other.y);
    }
    
    Vec2 operator-(const Vec2& other) const {
        return Vec2(x - other.x, y - other.y);
    }
    
    Vec2 operator*(double scalar) const {
        return Vec2(x * scalar, y * scalar);
    }
    
    Vec2 operator/(double scalar) const {
        if (scalar == 0) return Vec2(0, 0);
        return Vec2(x / scalar, y / scalar);
    }
    
    Vec2& operator+=(const Vec2& other) {
        x += other.x;
        y += other.y;
        return *this;
    }
    
    Vec2& operator-=(const Vec2& other) {
        x -= other.x;
        y -= other.y;
        return *this;
    }
    
    Vec2& operator*=(double scalar) {
        x *= scalar;
        y *= scalar;
        return *this;
    }
    
    double length() const {
        return std::sqrt(x * x + y * y);
    }
    
    double lengthSquared() const {
        return x * x + y * y;
    }
    
    Vec2 normalized() const {
        double len = length();
        if (len == 0) return Vec2(0, 0);
        return Vec2(x / len, y / len);
    }
    
    void normalize() {
        double len = length();
        if (len != 0) {
            x /= len;
            y /= len;
        }
    }
    
    double dot(const Vec2& other) const {
        return x * other.x + y * other.y;
    }
    
    double cross(const Vec2& other) const {
        return x * other.y - y * other.x;
    }
    
    Vec2 perpendicular() const {
        return Vec2(-y, x);
    }
    
    double distanceTo(const Vec2& other) const {
        return (*this - other).length();
    }
    
    double distanceSquaredTo(const Vec2& other) const {
        return (*this - other).lengthSquared();
    }
    
    Vec2 lerp(const Vec2& other, double t) const {
        return *this + (other - *this) * t;
    }
    
    Vec2 reflect(const Vec2& normal) const {
        return *this - normal * (2.0 * this->dot(normal));
    }
    
    double angleTo(const Vec2& other) const {
        double dot_product = this->dot(other);
        double lengths = this->length() * other.length();
        if (lengths == 0) return 0;
        return std::acos(std::max(-1.0, std::min(1.0, dot_product / lengths)));
    }
    
    Vec2 rotate(double angle) const {
        double cos_a = std::cos(angle);
        double sin_a = std::sin(angle);
        return Vec2(x * cos_a - y * sin_a, x * sin_a + y * cos_a);
    }
    
    static Vec2 fromAngle(double angle) {
        return Vec2(std::cos(angle), std::sin(angle));
    }
    
    double angle() const {
        return std::atan2(y, x);
    }
    
    Vec2 clamp(double max_length) const {
        double len = length();
        if (len > max_length) {
            return (*this / len) * max_length;
        }
        return *this;
    }
    
    bool isZero() const {
        return x == 0 && y == 0;
    }
    
    bool isNearZero(double epsilon = 1e-6) const {
        return std::abs(x) < epsilon && std::abs(y) < epsilon;
    }
};

// 색상 구조체
struct Color {
    unsigned char r, g, b, a;
    
    Color() : r(255), g(255), b(255), a(255) {}
    Color(unsigned char r, unsigned char g, unsigned char b, unsigned char a = 255) 
        : r(r), g(g), b(b), a(a) {}
    
    static Color fromHSV(double h, double s, double v) {
        double c = v * s;
        double x = c * (1 - std::abs(std::fmod(h / 60.0, 2) - 1));
        double m = v - c;
        
        double r1, g1, b1;
        if (h >= 0 && h < 60) {
            r1 = c; g1 = x; b1 = 0;
        } else if (h >= 60 && h < 120) {
            r1 = x; g1 = c; b1 = 0;
        } else if (h >= 120 && h < 180) {
            r1 = 0; g1 = c; b1 = x;
        } else if (h >= 180 && h < 240) {
            r1 = 0; g1 = x; b1 = c;
        } else if (h >= 240 && h < 300) {
            r1 = x; g1 = 0; b1 = c;
        } else {
            r1 = c; g1 = 0; b1 = x;
        }
        
        return Color(
            static_cast<unsigned char>((r1 + m) * 255),
            static_cast<unsigned char>((g1 + m) * 255),
            static_cast<unsigned char>((b1 + m) * 255)
        );
    }
    
    Color lerp(const Color& other, double t) const {
        return Color(
            static_cast<unsigned char>(r + (other.r - r) * t),
            static_cast<unsigned char>(g + (other.g - g) * t),
            static_cast<unsigned char>(b + (other.b - b) * t),
            static_cast<unsigned char>(a + (other.a - a) * t)
        );
    }
    
    Color withAlpha(unsigned char new_alpha) const {
        return Color(r, g, b, new_alpha);
    }
    
    static Color Red() { return Color(255, 0, 0); }
    static Color Green() { return Color(0, 255, 0); }
    static Color Blue() { return Color(0, 0, 255); }
    static Color Yellow() { return Color(255, 255, 0); }
    static Color Cyan() { return Color(0, 255, 255); }
    static Color Magenta() { return Color(255, 0, 255); }
    static Color White() { return Color(255, 255, 255); }
    static Color Black() { return Color(0, 0, 0); }
    static Color Gray() { return Color(128, 128, 128); }
};

// 입자 타입 열거형
enum class ParticleType {
    NORMAL,      // 일반 입자
    HEAVY,       // 무거운 입자
    LIGHT,       // 가벼운 입자
    CHARGED_POSITIVE,  // 양전하
    CHARGED_NEGATIVE,  // 음전하
    STATIC,      // 고정된 입자
    BOUNCY,      // 튀는 입자
    STICKY       // 끈적한 입자
};

// 입자 상태 플래그
struct ParticleFlags {
    bool is_alive : 1;
    bool is_static : 1;
    bool is_colliding : 1;
    bool is_selected : 1;
    bool is_frozen : 1;
    bool is_emitting : 1;
    bool has_trail : 1;
    bool is_affected_by_gravity : 1;
    
    ParticleFlags() : 
        is_alive(true), 
        is_static(false), 
        is_colliding(false),
        is_selected(false),
        is_frozen(false),
        is_emitting(false),
        has_trail(false),
        is_affected_by_gravity(true) {}
};

// 입자 클래스
class Particle {
public:
    // 생성자
    Particle();
    Particle(const Vec2& pos, const Vec2& vel, double mass, double radius);
    Particle(double x, double y, double vx, double vy, double mass, double radius);
    
    // 복사 생성자 및 대입 연산자
    Particle(const Particle& other);
    Particle& operator=(const Particle& other);
    
    // 이동 생성자 및 대입 연산자
    Particle(Particle&& other) noexcept;
    Particle& operator=(Particle&& other) noexcept;
    
    // 소멸자
    ~Particle();
    
    // 위치 관련
    void setPosition(const Vec2& pos);
    void setPosition(double x, double y);
    Vec2 getPosition() const { return position; }
    double getX() const { return position.x; }
    double getY() const { return position.y; }
    
    // 속도 관련
    void setVelocity(const Vec2& vel);
    void setVelocity(double vx, double vy);
    Vec2 getVelocity() const { return velocity; }
    double getSpeed() const { return velocity.length(); }
    
    // 가속도 관련
    void setAcceleration(const Vec2& acc);
    Vec2 getAcceleration() const { return acceleration; }
    void addAcceleration(const Vec2& acc);
    void clearAcceleration();
    
    // 힘 관련
    void applyForce(const Vec2& force);
    void applyImpulse(const Vec2& impulse);
    void clearForces();
    Vec2 getTotalForce() const { return accumulated_force; }
    
    // 물리 속성
    void setMass(double m);
    double getMass() const { return mass; }
    double getInverseMass() const { return inverse_mass; }
    
    void setRadius(double r);
    double getRadius() const { return radius; }
    
    void setRestitution(double e);
    double getRestitution() const { return restitution; }
    
    void setFriction(double f);
    double getFriction() const { return friction; }
    
    void setDrag(double d);
    double getDrag() const { return drag; }
    
    // 타입 관련
    void setType(ParticleType t);
    ParticleType getType() const { return type; }
    
    // 색상 관련
    void setColor(const Color& c);
    Color getColor() const { return color; }
    void setColorFromVelocity(double max_speed);
    void setColorFromType();
    
    // 플래그 관련
    void setAlive(bool alive) { flags.is_alive = alive; }
    bool isAlive() const { return flags.is_alive; }
    
    void setStatic(bool is_static) { flags.is_static = is_static; }
    bool isStatic() const { return flags.is_static; }
    
    void setColliding(bool colliding) { flags.is_colliding = colliding; }
    bool isColliding() const { return flags.is_colliding; }
    
    void setSelected(bool selected) { flags.is_selected = selected; }
    bool isSelected() const { return flags.is_selected; }
    
    void setFrozen(bool frozen) { flags.is_frozen = frozen; }
    bool isFrozen() const { return flags.is_frozen; }
    
    void setAffectedByGravity(bool affected) { flags.is_affected_by_gravity = affected; }
    bool isAffectedByGravity() const { return flags.is_affected_by_gravity; }
    
    // 업데이트 및 통합
    void update(double dt);
    void integrate(double dt);
    void verletIntegrate(double dt);
    void eulerIntegrate(double dt);
    void rk4Integrate(double dt);
    
    // 충돌 관련
    bool intersects(const Particle& other) const;
    double distanceTo(const Particle& other) const;
    double distanceSquaredTo(const Particle& other) const;
    bool isInBounds(double min_x, double min_y, double max_x, double max_y) const;
    void constrainToBounds(double min_x, double min_y, double max_x, double max_y);
    void bounceOffBounds(double min_x, double min_y, double max_x, double max_y);
    
    // 에너지 관련
    double getKineticEnergy() const;
    double getPotentialEnergy(double gravity, double ground_level) const;
    double getTotalEnergy(double gravity, double ground_level) const;
    double getMomentum() const;
    
    // 유틸리티
    void stop();
    void reverse();
    void randomizeVelocity(double max_speed);
    void limitSpeed(double max_speed);
    void addNoise(double amount);
    
    // 수명 관련
    void setLifetime(double lifetime);
    double getLifetime() const { return lifetime; }
    double getAge() const { return age; }
    bool hasExpired() const { return lifetime > 0 && age >= lifetime; }
    void resetAge() { age = 0; }
    
    // 전하 관련 (charged particle)
    void setCharge(double q);
    double getCharge() const { return charge; }
    
    // 트레일 관련
    void enableTrail(size_t trail_length);
    void disableTrail();
    void updateTrail();
    const std::vector<Vec2>& getTrail() const { return trail_positions; }
    
    // ID 관련
    unsigned int getId() const { return id; }
    
    // 이전 위치 (충돌 해결용)
    Vec2 getPreviousPosition() const { return previous_position; }
    void storePreviousPosition() { previous_position = position; }
    
    // 디버그 정보
    void printInfo() const;
    std::string toString() const;

private:
    // 기본 물리 속성
    Vec2 position;
    Vec2 velocity;
    Vec2 acceleration;
    Vec2 accumulated_force;
    
    double mass;
    double inverse_mass;
    double radius;
    
    // 재질 속성
    double restitution;  // 반발 계수 (0~1)
    double friction;     // 마찰 계수
    double drag;         // 공기 저항
    
    // 입자 타입 및 속성
    ParticleType type;
    Color color;
    ParticleFlags flags;
    
    // 수명 관련
    double lifetime;  // -1이면 무한
    double age;
    
    // 전하 (charged particle)
    double charge;
    
    // 트레일
    std::vector<Vec2> trail_positions;
    size_t max_trail_length;
    
    // 이전 위치 (Verlet 적분 및 충돌 해결용)
    Vec2 previous_position;
    
    // 고유 ID
    unsigned int id;
    static unsigned int next_id;
    
    // 내부 헬퍼 함수
    void updateColor();
    void applyDrag(double dt);
    Vec2 computeRK4Acceleration(const Vec2& pos, const Vec2& vel, double dt);
};

// 입자 컬렉션 관리 클래스
class ParticleCollection {
public:
    ParticleCollection();
    ~ParticleCollection();
    
    // 입자 추가/제거
    void addParticle(const Particle& particle);
    void addParticle(Particle&& particle);
    void removeParticle(unsigned int id);
    void removeDeadParticles();
    void clear();
    
    // 입자 접근
    Particle* getParticle(unsigned int id);
    const Particle* getParticle(unsigned int id) const;
    std::vector<Particle>& getParticles() { return particles; }
    const std::vector<Particle>& getParticles() const { return particles; }
    
    size_t size() const { return particles.size(); }
    bool empty() const { return particles.empty(); }
    
    // 입자 생성 헬퍼
    void createParticles(size_t count, const Vec2& center, double spread);
    void createGrid(size_t rows, size_t cols, const Vec2& start, double spacing);
    void createCircle(size_t count, const Vec2& center, double radius);
    void createExplosion(size_t count, const Vec2& center, double speed);
    
    // 일괄 업데이트
    void updateAll(double dt);
    void integrateAll(double dt);
    
    // 통계
    size_t countAlive() const;
    size_t countByType(ParticleType type) const;
    double getTotalMass() const;
    double getTotalKineticEnergy() const;
    Vec2 getCenterOfMass() const;
    Vec2 getAverageVelocity() const;
    
    // 선택 관련
    void selectInRadius(const Vec2& center, double radius);
    void deselectAll();
    std::vector<Particle*> getSelected();
    
    // 필터링
    std::vector<Particle*> getParticlesInRadius(const Vec2& center, double radius);
    std::vector<Particle*> getParticlesInBox(const Vec2& min, const Vec2& max);
    std::vector<Particle*> getParticlesByType(ParticleType type);
    
private:
    std::vector<Particle> particles;
    
    // 내부 헬퍼
    void compactParticles();
};

// 입자 이미터 클래스
class ParticleEmitter {
public:
    ParticleEmitter();
    ParticleEmitter(const Vec2& position, double emission_rate);
    
    void setPosition(const Vec2& pos) { position = pos; }
    Vec2 getPosition() const { return position; }
    
    void setEmissionRate(double rate) { emission_rate = rate; }
    double getEmissionRate() const { return emission_rate; }
    
    void setParticleLifetime(double lifetime) { particle_lifetime = lifetime; }
    void setParticleSpeed(double min, double max) { 
        particle_speed_min = min; 
        particle_speed_max = max; 
    }
    void setParticleMass(double min, double max) {
        particle_mass_min = min;
        particle_mass_max = max;
    }
    void setParticleRadius(double min, double max) {
        particle_radius_min = min;
        particle_radius_max = max;
    }
    void setEmissionAngle(double angle, double spread) {
        emission_angle = angle;
        emission_spread = spread;
    }
    void setParticleType(ParticleType type) { particle_type = type; }
    void setParticleColor(const Color& c) { particle_color = c; }
    
    void setActive(bool active) { is_active = active; }
    bool isActive() const { return is_active; }
    
    void update(double dt, ParticleCollection& collection);
    void emitParticles(size_t count, ParticleCollection& collection);
    
    void reset();

private:
    Vec2 position;
    double emission_rate;  // particles per second
    double accumulated_time;
    
    // 입자 속성 범위
    double particle_lifetime;
    double particle_speed_min, particle_speed_max;
    double particle_mass_min, particle_mass_max;
    double particle_radius_min, particle_radius_max;
    double emission_angle;
    double emission_spread;
    ParticleType particle_type;
    Color particle_color;
    
    bool is_active;
    
    // 헬퍼 함수
    double randomInRange(double min, double max) const;
    Vec2 randomDirection() const;
    Particle createParticle() const;
};

#endif // PARTICLE_H