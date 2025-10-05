#ifndef QUADTREE_H
#define QUADTREE_H

#include "Particle.h"
#include <memory>
#include <vector>
#include <functional>

// 사각형 영역 구조체
struct Rectangle {
    double x, y;        // 중심 좌표
    double width, height;  // 폭과 높이
    
    Rectangle() : x(0), y(0), width(0), height(0) {}
    Rectangle(double x, double y, double w, double h) 
        : x(x), y(y), width(w), height(h) {}
    
    bool contains(const Vec2& point) const {
        return point.x >= x - width / 2 && point.x <= x + width / 2 &&
               point.y >= y - height / 2 && point.y <= y + height / 2;
    }
    
    bool contains(const Particle& particle) const {
        return contains(particle.getPosition());
    }
    
    bool intersects(const Rectangle& other) const {
        return !(other.x - other.width / 2 > x + width / 2 ||
                other.x + other.width / 2 < x - width / 2 ||
                other.y - other.height / 2 > y + height / 2 ||
                other.y + other.height / 2 < y - height / 2);
    }
    
    bool intersectsCircle(const Vec2& center, double radius) const {
        // 원과 사각형의 교차 검사
        double closest_x = std::max(x - width / 2, std::min(center.x, x + width / 2));
        double closest_y = std::max(y - height / 2, std::min(center.y, y + height / 2));
        
        double distance_x = center.x - closest_x;
        double distance_y = center.y - closest_y;
        
        return (distance_x * distance_x + distance_y * distance_y) < (radius * radius);
    }
    
    double distanceTo(const Vec2& point) const {
        double dx = std::max(0.0, std::abs(point.x - x) - width / 2);
        double dy = std::max(0.0, std::abs(point.y - y) - height / 2);
        return std::sqrt(dx * dx + dy * dy);
    }
    
    Vec2 getCenter() const {
        return Vec2(x, y);
    }
    
    Vec2 getMin() const {
        return Vec2(x - width / 2, y - height / 2);
    }
    
    Vec2 getMax() const {
        return Vec2(x + width / 2, y + height / 2);
    }
    
    double getArea() const {
        return width * height;
    }
    
    Rectangle subdivide(int quadrant) const {
        double new_width = width / 2;
        double new_height = height / 2;
        
        switch (quadrant) {
            case 0: // NE
                return Rectangle(x + new_width / 2, y - new_height / 2, new_width, new_height);
            case 1: // NW
                return Rectangle(x - new_width / 2, y - new_height / 2, new_width, new_height);
            case 2: // SW
                return Rectangle(x - new_width / 2, y + new_height / 2, new_width, new_height);
            case 3: // SE
                return Rectangle(x + new_width / 2, y + new_height / 2, new_width, new_height);
            default:
                return *this;
        }
    }
};

// QuadTree 노드 클래스
class QuadTreeNode {
public:
    QuadTreeNode(const Rectangle& boundary, int capacity);
    ~QuadTreeNode();
    
    // 입자 삽입
    bool insert(Particle* particle);
    
    // 범위 쿼리
    void query(const Rectangle& range, std::vector<Particle*>& found) const;
    void queryCircle(const Vec2& center, double radius, std::vector<Particle*>& found) const;
    void queryNearest(const Vec2& point, int k, std::vector<Particle*>& found) const;
    
    // 영역 내 모든 입자 가져오기
    void getAllParticles(std::vector<Particle*>& particles) const;
    
    // 트리 정보
    int getDepth() const;
    int getParticleCount() const;
    int getNodeCount() const;
    bool isDivided() const { return divided; }
    
    // 경계 가져오기
    Rectangle getBoundary() const { return boundary; }
    
    // 트리 초기화
    void clear();
    
    // 디버그
    void printTree(int indent = 0) const;
    
private:
    Rectangle boundary;
    int capacity;
    std::vector<Particle*> particles;
    bool divided;
    
    // 4개의 자식 노드
    std::unique_ptr<QuadTreeNode> northeast;
    std::unique_ptr<QuadTreeNode> northwest;
    std::unique_ptr<QuadTreeNode> southwest;
    std::unique_ptr<QuadTreeNode> southeast;
    
    // 내부 함수
    void subdivide();
    int getQuadrant(const Vec2& point) const;
};

// QuadTree 클래스 (사용하기 쉬운 인터페이스)
class QuadTree {
public:
    QuadTree(const Rectangle& boundary, int capacity = 4);
    ~QuadTree();
    
    // 입자 삽입
    void insert(Particle* particle);
    void insertAll(std::vector<Particle>& particles);
    void insertAll(ParticleCollection& collection);
    
    // 검색
    std::vector<Particle*> query(const Rectangle& range) const;
    std::vector<Particle*> queryCircle(const Vec2& center, double radius) const;
    std::vector<Particle*> queryNearest(const Vec2& point, int k) const;
    std::vector<Particle*> getAllParticles() const;
    
    // 충돌 감지용 - 가까운 입자 쌍 찾기
    void findPotentialCollisions(std::vector<std::pair<Particle*, Particle*>>& collisions) const;
    void findParticlesNear(Particle* particle, double search_radius, 
                          std::vector<Particle*>& nearby) const;
    
    // 트리 재구성
    void rebuild(std::vector<Particle>& particles);
    void rebuild(ParticleCollection& collection);
    void clear();
    
    // 트리 정보
    int getDepth() const;
    int getParticleCount() const;
    int getNodeCount() const;
    Rectangle getBoundary() const { return root->getBoundary(); }
    
    // 최적화
    void optimize();  // 빈 노드 제거 등
    
    // 통계
    struct Stats {
        int total_nodes;
        int leaf_nodes;
        int max_depth;
        int total_particles;
        double avg_particles_per_leaf;
        double load_factor;
    };
    Stats getStats() const;
    
    // 디버그
    void printTree() const;
    
private:
    std::unique_ptr<QuadTreeNode> root;
    int capacity;
    
    // 내부 헬퍼 함수
    void findCollisionsInNode(const QuadTreeNode* node, 
                             std::vector<std::pair<Particle*, Particle*>>& collisions) const;
    void collectStats(const QuadTreeNode* node, Stats& stats, int depth) const;
};

// 공간 해싱을 사용한 대안 구조 (더 빠른 동적 삽입/삭제)
class SpatialHash {
public:
    SpatialHash(double cell_size, const Rectangle& bounds);
    ~SpatialHash();
    
    // 입자 관리
    void insert(Particle* particle);
    void remove(Particle* particle);
    void update(Particle* particle);  // 위치 변경 시
    void clear();
    
    // 검색
    std::vector<Particle*> query(const Rectangle& range) const;
    std::vector<Particle*> queryCircle(const Vec2& center, double radius) const;
    std::vector<Particle*> queryCell(int cell_x, int cell_y) const;
    
    // 충돌 감지
    void findPotentialCollisions(std::vector<std::pair<Particle*, Particle*>>& collisions) const;
    void findParticlesNear(Particle* particle, double search_radius,
                          std::vector<Particle*>& nearby) const;
    
    // 재구성
    void rebuild(std::vector<Particle>& particles);
    void rebuild(ParticleCollection& collection);
    
    // 설정
    void setCellSize(double size);
    double getCellSize() const { return cell_size; }
    
    // 통계
    int getCellCount() const;
    int getParticleCount() const;
    double getAverageParticlesPerCell() const;
    int getMaxParticlesInCell() const;
    
private:
    double cell_size;
    Rectangle bounds;
    
    // 해시 테이블: (cell_x, cell_y) -> particles
    std::unordered_map<long long, std::vector<Particle*>> cells;
    
    // 입자 -> 셀 매핑 (빠른 업데이트를 위해)
    std::unordered_map<Particle*, std::pair<int, int>> particle_to_cell;
    
    // 헬퍼 함수
    std::pair<int, int> getCell(const Vec2& position) const;
    long long getCellKey(int cell_x, int cell_y) const;
    std::vector<std::pair<int, int>> getCellsInRange(const Rectangle& range) const;
    std::vector<std::pair<int, int>> getCellsInCircle(const Vec2& center, double radius) const;
};

// 그리드 기반 충돌 감지 (매우 균일한 분포에 최적화)
class UniformGrid {
public:
    UniformGrid(int grid_width, int grid_height, double cell_size);
    ~UniformGrid();
    
    // 입자 삽입
    void insert(Particle* particle);
    void insertAll(std::vector<Particle>& particles);
    void insertAll(ParticleCollection& collection);
    void clear();
    
    // 검색
    std::vector<Particle*> query(const Rectangle& range) const;
    std::vector<Particle*> queryCircle(const Vec2& center, double radius) const;
    std::vector<Particle*> getCell(int x, int y) const;
    
    // 충돌 감지
    void findPotentialCollisions(std::vector<std::pair<Particle*, Particle*>>& collisions) const;
    void findParticlesNear(Particle* particle, double search_radius,
                          std::vector<Particle*>& nearby) const;
    
    // 그리드 정보
    int getGridWidth() const { return grid_width; }
    int getGridHeight() const { return grid_height; }
    double getCellSize() const { return cell_size; }
    int getTotalCells() const { return grid_width * grid_height; }
    
    // 통계
    int getParticleCount() const;
    int getNonEmptyCells() const;
    double getAverageParticlesPerCell() const;
    int getMaxParticlesInCell() const;
    
private:
    int grid_width;
    int grid_height;
    double cell_size;
    
    // 2D 그리드 (각 셀은 입자 포인터 벡터)
    std::vector<std::vector<std::vector<Particle*>>> grid;
    
    // 헬퍼 함수
    bool isValidCell(int x, int y) const;
    std::pair<int, int> worldToGrid(const Vec2& position) const;
    Vec2 gridToWorld(int x, int y) const;
    std::vector<std::pair<int, int>> getCellsInRange(const Rectangle& range) const;
};

// 충돌 쌍 구조체
struct CollisionPair {
    Particle* p1;
    Particle* p2;
    double distance;
    Vec2 normal;  // p1에서 p2로의 방향
    double penetration;
    
    CollisionPair(Particle* a, Particle* b)
        : p1(a), p2(b), distance(0), normal(0, 0), penetration(0) {
        computeCollisionData();
    }
    
    void computeCollisionData() {
        Vec2 diff = p2->getPosition() - p1->getPosition();
        distance = diff.length();
        
        if (distance > 0) {
            normal = diff / distance;
        } else {
            normal = Vec2(1, 0);  // 기본 방향
        }
        
        double radii_sum = p1->getRadius() + p2->getRadius();
        penetration = radii_sum - distance;
    }
    
    bool isColliding() const {
        return penetration > 0;
    }
    
    // 충돌 해결을 위한 임펄스 계산
    Vec2 computeImpulse() const {
        if (!isColliding()) return Vec2(0, 0);
        
        Vec2 relative_velocity = p2->getVelocity() - p1->getVelocity();
        double velocity_along_normal = relative_velocity.dot(normal);
        
        // 이미 분리 중이면 충돌 무시
        if (velocity_along_normal > 0) return Vec2(0, 0);
        
        // 반발 계수 (두 입자의 평균)
        double restitution = (p1->getRestitution() + p2->getRestitution()) * 0.5;
        
        // 임펄스 크기 계산
        double impulse_magnitude = -(1 + restitution) * velocity_along_normal;
        impulse_magnitude /= (p1->getInverseMass() + p2->getInverseMass());
        
        return normal * impulse_magnitude;
    }
    
    // 위치 보정 (penetration 해결)
    void resolvePosition(double percent = 0.8, double slop = 0.01) const {
        if (penetration <= slop) return;
        
        double correction_magnitude = (penetration - slop) * percent;
        Vec2 correction = normal * correction_magnitude;
        
        double total_inverse_mass = p1->getInverseMass() + p2->getInverseMass();
        if (total_inverse_mass <= 0) return;
        
        if (!p1->isStatic()) {
            Vec2 pos1 = p1->getPosition() - correction * (p1->getInverseMass() / total_inverse_mass);
            p1->setPosition(pos1);
        }
        
        if (!p2->isStatic()) {
            Vec2 pos2 = p2->getPosition() + correction * (p2->getInverseMass() / total_inverse_mass);
            p2->setPosition(pos2);
        }
    }
};

// 충돌 감지 시스템
class CollisionDetector {
public:
    enum class Method {
        BRUTE_FORCE,    // O(n²) - 작은 입자 수에 적합
        QUADTREE,       // O(n log n) - 클러스터링된 분포
        SPATIAL_HASH,   // O(n) - 균일한 분포
        UNIFORM_GRID    // O(n) - 매우 균일한 분포
    };
    
    CollisionDetector(Method method = Method::QUADTREE);
    ~CollisionDetector();
    
    // 충돌 감지 메소드 설정
    void setMethod(Method method);
    Method getMethod() const { return current_method; }
    
    // 공간 구조 설정
    void setBounds(const Rectangle& bounds);
    void setCellSize(double size);  // Spatial hash/Grid용
    void setCapacity(int capacity);  // QuadTree용
    
    // 충돌 감지
    void detectCollisions(ParticleCollection& collection, 
                         std::vector<CollisionPair>& collisions);
    void detectCollisions(std::vector<Particle>& particles,
                         std::vector<CollisionPair>& collisions);
    
    // 브로드 페이즈 (잠재적 충돌 쌍 찾기)
    void broadPhase(ParticleCollection& collection,
                   std::vector<std::pair<Particle*, Particle*>>& pairs);
    
    // 내로우 페이즈 (정확한 충돌 확인)
    void narrowPhase(const std::vector<std::pair<Particle*, Particle*>>& pairs,
                    std::vector<CollisionPair>& collisions);
    
    // 충돌 해결
    void resolveCollisions(std::vector<CollisionPair>& collisions);
    
    // 통계
    int getLastBroadPhaseCount() const { return last_broad_phase_count; }
    int getLastNarrowPhaseCount() const { return last_narrow_phase_count; }
    int getLastCollisionCount() const { return last_collision_count; }
    double getLastDetectionTime() const { return last_detection_time; }
    
    // 최적화 설정
    void setMaxIterations(int iterations) { max_iterations = iterations; }
    void setPositionCorrectionPercent(double percent) { position_correction = percent; }
    void setSlop(double s) { slop = s; }
    
private:
    Method current_method;
    
    // 공간 구조들
    std::unique_ptr<QuadTree> quadtree;
    std::unique_ptr<SpatialHash> spatial_hash;
    std::unique_ptr<UniformGrid> uniform_grid;
    
    // 설정
    Rectangle bounds;
    double cell_size;
    int capacity;
    int max_iterations;
    double position_correction;
    double slop;
    
    // 통계
    int last_broad_phase_count;
    int last_narrow_phase_count;
    int last_collision_count;
    double last_detection_time;
    
    // 내부 함수
    void bruteForceBroadPhase(std::vector<Particle>& particles,
                             std::vector<std::pair<Particle*, Particle*>>& pairs);
    void rebuildSpatialStructure(ParticleCollection& collection);
    bool checkCollision(Particle* p1, Particle* p2) const;
};

// 공간 쿼리 헬퍼 클래스
class SpatialQuery {
public:
    // 범위 쿼리
    static std::vector<Particle*> inRectangle(
        ParticleCollection& collection, const Rectangle& rect);
    
    static std::vector<Particle*> inCircle(
        ParticleCollection& collection, const Vec2& center, double radius);
    
    // K-최근접 이웃
    static std::vector<Particle*> kNearest(
        ParticleCollection& collection, const Vec2& point, int k);
    
    // 거리 내 모든 입자
    static std::vector<Particle*> withinDistance(
        ParticleCollection& collection, const Vec2& point, double distance);
    
    // 레이캐스팅 (광선과 첫 번째로 충돌하는 입자)
    static Particle* raycast(
        ParticleCollection& collection, const Vec2& origin, 
        const Vec2& direction, double max_distance = -1);
    
    // 레이 vs 입자 교차 테스트
    static bool rayIntersectsParticle(
        const Vec2& ray_origin, const Vec2& ray_direction,
        const Particle& particle, double& hit_distance);
    
private:
    struct ParticleDistance {
        Particle* particle;
        double distance;
        
        bool operator<(const ParticleDistance& other) const {
            return distance < other.distance;
        }
    };
};

#endif // QUADTREE_H