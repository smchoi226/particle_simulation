#include "QuadTree.h"
#include <algorithm>
#include <queue>
#include <cmath>
#include <chrono>
#include <iostream>

// ==================== QuadTreeNode 구현 ====================

QuadTreeNode::QuadTreeNode(const Rectangle& boundary, int capacity)
    : boundary(boundary), capacity(capacity), divided(false)
{
    particles.reserve(capacity);
}

QuadTreeNode::~QuadTreeNode() {
}

bool QuadTreeNode::insert(Particle* particle) {
    if (!boundary.contains(particle->getPosition())) {
        return false;
    }
    
    if (particles.size() < static_cast<size_t>(capacity) && !divided) {
        particles.push_back(particle);
        return true;
    }
    
    if (!divided) {
        subdivide();
    }
    
    if (northeast->insert(particle)) return true;
    if (northwest->insert(particle)) return true;
    if (southwest->insert(particle)) return true;
    if (southeast->insert(particle)) return true;
    
    return false;
}

void QuadTreeNode::subdivide() {
    northeast = std::make_unique<QuadTreeNode>(boundary.subdivide(0), capacity);
    northwest = std::make_unique<QuadTreeNode>(boundary.subdivide(1), capacity);
    southwest = std::make_unique<QuadTreeNode>(boundary.subdivide(2), capacity);
    southeast = std::make_unique<QuadTreeNode>(boundary.subdivide(3), capacity);
    
    // 기존 입자들을 자식 노드로 재배치
    for (Particle* p : particles) {
        northeast->insert(p) || northwest->insert(p) || 
        southwest->insert(p) || southeast->insert(p);
    }
    
    particles.clear();
    divided = true;
}

void QuadTreeNode::query(const Rectangle& range, std::vector<Particle*>& found) const {
    if (!boundary.intersects(range)) {
        return;
    }
    
    for (Particle* p : particles) {
        if (range.contains(p->getPosition())) {
            found.push_back(p);
        }
    }
    
    if (divided) {
        northeast->query(range, found);
        northwest->query(range, found);
        southwest->query(range, found);
        southeast->query(range, found);
    }
}

void QuadTreeNode::queryCircle(const Vec2& center, double radius, 
                               std::vector<Particle*>& found) const {
    if (!boundary.intersectsCircle(center, radius)) {
        return;
    }
    
    double radius_squared = radius * radius;
    for (Particle* p : particles) {
        if (p->getPosition().distanceSquaredTo(center) < radius_squared) {
            found.push_back(p);
        }
    }
    
    if (divided) {
        northeast->queryCircle(center, radius, found);
        northwest->queryCircle(center, radius, found);
        southwest->queryCircle(center, radius, found);
        southeast->queryCircle(center, radius, found);
    }
}

void QuadTreeNode::queryNearest(const Vec2& point, int k, 
                                std::vector<Particle*>& found) const {
    // 간단한 구현: 모든 입자를 거리순으로 정렬
    std::vector<std::pair<double, Particle*>> distances;
    getAllParticles(found);
    
    for (Particle* p : found) {
        double dist = p->getPosition().distanceSquaredTo(point);
        distances.push_back({dist, p});
    }
    
    std::sort(distances.begin(), distances.end());
    
    found.clear();
    for (int i = 0; i < k && i < static_cast<int>(distances.size()); ++i) {
        found.push_back(distances[i].second);
    }
}

void QuadTreeNode::getAllParticles(std::vector<Particle*>& result) const {
    for (Particle* p : particles) {
        result.push_back(p);
    }
    
    if (divided) {
        northeast->getAllParticles(result);
        northwest->getAllParticles(result);
        southwest->getAllParticles(result);
        southeast->getAllParticles(result);
    }
}

int QuadTreeNode::getDepth() const {
    if (!divided) return 1;
    
    return 1 + std::max({
        northeast->getDepth(),
        northwest->getDepth(),
        southwest->getDepth(),
        southeast->getDepth()
    });
}

int QuadTreeNode::getParticleCount() const {
    int count = particles.size();
    
    if (divided) {
        count += northeast->getParticleCount();
        count += northwest->getParticleCount();
        count += southwest->getParticleCount();
        count += southeast->getParticleCount();
    }
    
    return count;
}

int QuadTreeNode::getNodeCount() const {
    int count = 1;
    
    if (divided) {
        count += northeast->getNodeCount();
        count += northwest->getNodeCount();
        count += southwest->getNodeCount();
        count += southeast->getNodeCount();
    }
    
    return count;
}

void QuadTreeNode::clear() {
    particles.clear();
    
    if (divided) {
        northeast.reset();
        northwest.reset();
        southwest.reset();
        southeast.reset();
        divided = false;
    }
}

void QuadTreeNode::printTree(int indent) const {
    for (int i = 0; i < indent; ++i) std::cout << "  ";
    std::cout << "Node: " << particles.size() << " particles, "
              << "bounds=(" << boundary.x << "," << boundary.y << ","
              << boundary.width << "," << boundary.height << ")\n";
    
    if (divided) {
        northeast->printTree(indent + 1);
        northwest->printTree(indent + 1);
        southwest->printTree(indent + 1);
        southeast->printTree(indent + 1);
    }
}

// ==================== QuadTree 구현 ====================

QuadTree::QuadTree(const Rectangle& boundary, int capacity)
    : capacity(capacity)
{
    root = std::make_unique<QuadTreeNode>(boundary, capacity);
}

QuadTree::~QuadTree() {
}

void QuadTree::insert(Particle* particle) {
    root->insert(particle);
}

void QuadTree::insertAll(std::vector<Particle>& particles) {
    for (auto& p : particles) {
        if (p.isAlive()) {
            insert(&p);
        }
    }
}

void QuadTree::insertAll(ParticleCollection& collection) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            insert(&p);
        }
    }
}

std::vector<Particle*> QuadTree::query(const Rectangle& range) const {
    std::vector<Particle*> found;
    root->query(range, found);
    return found;
}

std::vector<Particle*> QuadTree::queryCircle(const Vec2& center, double radius) const {
    std::vector<Particle*> found;
    root->queryCircle(center, radius, found);
    return found;
}

std::vector<Particle*> QuadTree::queryNearest(const Vec2& point, int k) const {
    std::vector<Particle*> found;
    root->queryNearest(point, k, found);
    return found;
}

std::vector<Particle*> QuadTree::getAllParticles() const {
    std::vector<Particle*> particles;
    root->getAllParticles(particles);
    return particles;
}

void QuadTree::findPotentialCollisions(
    std::vector<std::pair<Particle*, Particle*>>& collisions) const {
    findCollisionsInNode(root.get(), collisions);
}

void QuadTree::findCollisionsInNode(
    const QuadTreeNode* node,
    std::vector<std::pair<Particle*, Particle*>>& collisions) const {
    
    std::vector<Particle*> particles;
    node->getAllParticles(particles);
    
    // 같은 노드 내 입자들끼리 충돌 검사
    for (size_t i = 0; i < particles.size(); ++i) {
        for (size_t j = i + 1; j < particles.size(); ++j) {
            collisions.push_back({particles[i], particles[j]});
        }
    }
}

void QuadTree::findParticlesNear(Particle* particle, double search_radius,
                                 std::vector<Particle*>& nearby) const {
    Vec2 pos = particle->getPosition();
    nearby = queryCircle(pos, search_radius);
    
    // 자기 자신 제거
    nearby.erase(
        std::remove(nearby.begin(), nearby.end(), particle),
        nearby.end()
    );
}

void QuadTree::rebuild(std::vector<Particle>& particles) {
    clear();
    insertAll(particles);
}

void QuadTree::rebuild(ParticleCollection& collection) {
    clear();
    insertAll(collection);
}

void QuadTree::clear() {
    root->clear();
}

int QuadTree::getDepth() const {
    return root->getDepth();
}

int QuadTree::getParticleCount() const {
    return root->getParticleCount();
}

int QuadTree::getNodeCount() const {
    return root->getNodeCount();
}

void QuadTree::optimize() {
    // 비어있는 노드 정리 등의 최적화
    // 현재는 rebuild로 대체 가능
}

QuadTree::Stats QuadTree::getStats() const {
    Stats stats = {0, 0, 0, 0, 0.0, 0.0};
    collectStats(root.get(), stats, 0);
    
    if (stats.leaf_nodes > 0) {
        stats.avg_particles_per_leaf = 
            static_cast<double>(stats.total_particles) / stats.leaf_nodes;
    }
    
    stats.load_factor = static_cast<double>(stats.total_particles) / 
                       (stats.total_nodes * capacity);
    
    return stats;
}

void QuadTree::collectStats(const QuadTreeNode* node, Stats& stats, int depth) const {
    if (!node) return;
    
    stats.total_nodes++;
    stats.max_depth = std::max(stats.max_depth, depth);
    
    if (!node->isDivided()) {
        stats.leaf_nodes++;
        std::vector<Particle*> particles;
        node->getAllParticles(particles);
        stats.total_particles += particles.size();
    } else {
        // 재귀적으로 자식 노드 처리
        // 실제 구현에서는 자식 노드 접근이 필요
    }
}

void QuadTree::printTree() const {
    root->printTree();
}

// ==================== SpatialHash 구현 ====================

SpatialHash::SpatialHash(double cell_size, const Rectangle& bounds)
    : cell_size(cell_size), bounds(bounds)
{
}

SpatialHash::~SpatialHash() {
}

void SpatialHash::insert(Particle* particle) {
    auto cell = getCell(particle->getPosition());
    long long key = getCellKey(cell.first, cell.second);
    
    cells[key].push_back(particle);
    particle_to_cell[particle] = cell;
}

void SpatialHash::remove(Particle* particle) {
    auto it = particle_to_cell.find(particle);
    if (it == particle_to_cell.end()) return;
    
    long long key = getCellKey(it->second.first, it->second.second);
    auto& cell_particles = cells[key];
    
    cell_particles.erase(
        std::remove(cell_particles.begin(), cell_particles.end(), particle),
        cell_particles.end()
    );
    
    particle_to_cell.erase(it);
}

void SpatialHash::update(Particle* particle) {
    auto new_cell = getCell(particle->getPosition());
    auto it = particle_to_cell.find(particle);
    
    if (it != particle_to_cell.end()) {
        auto old_cell = it->second;
        if (old_cell != new_cell) {
            remove(particle);
            insert(particle);
        }
    } else {
        insert(particle);
    }
}

void SpatialHash::clear() {
    cells.clear();
    particle_to_cell.clear();
}

std::vector<Particle*> SpatialHash::query(const Rectangle& range) const {
    std::vector<Particle*> result;
    auto cell_range = getCellsInRange(range);
    
    for (const auto& cell : cell_range) {
        long long key = getCellKey(cell.first, cell.second);
        auto it = cells.find(key);
        if (it != cells.end()) {
            for (Particle* p : it->second) {
                if (range.contains(p->getPosition())) {
                    result.push_back(p);
                }
            }
        }
    }
    
    return result;
}

std::vector<Particle*> SpatialHash::queryCircle(const Vec2& center, double radius) const {
    std::vector<Particle*> result;
    auto cell_range = getCellsInCircle(center, radius);
    double radius_squared = radius * radius;
    
    for (const auto& cell : cell_range) {
        long long key = getCellKey(cell.first, cell.second);
        auto it = cells.find(key);
        if (it != cells.end()) {
            for (Particle* p : it->second) {
                if (p->getPosition().distanceSquaredTo(center) < radius_squared) {
                    result.push_back(p);
                }
            }
        }
    }
    
    return result;
}

std::vector<Particle*> SpatialHash::queryCell(int cell_x, int cell_y) const {
    long long key = getCellKey(cell_x, cell_y);
    auto it = cells.find(key);
    
    if (it != cells.end()) {
        return it->second;
    }
    
    return std::vector<Particle*>();
}

void SpatialHash::findPotentialCollisions(
    std::vector<std::pair<Particle*, Particle*>>& collisions) const {
    
    for (const auto& cell_pair : cells) {
        const auto& particles = cell_pair.second;
        
        // 같은 셀 내 충돌
        for (size_t i = 0; i < particles.size(); ++i) {
            for (size_t j = i + 1; j < particles.size(); ++j) {
                collisions.push_back({particles[i], particles[j]});
            }
        }
    }
}

void SpatialHash::findParticlesNear(Particle* particle, double search_radius,
                                    std::vector<Particle*>& nearby) const {
    nearby = queryCircle(particle->getPosition(), search_radius);
    
    nearby.erase(
        std::remove(nearby.begin(), nearby.end(), particle),
        nearby.end()
    );
}

void SpatialHash::rebuild(std::vector<Particle>& particles) {
    clear();
    for (auto& p : particles) {
        if (p.isAlive()) {
            insert(&p);
        }
    }
}

void SpatialHash::rebuild(ParticleCollection& collection) {
    clear();
    for (auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            insert(&p);
        }
    }
}

void SpatialHash::setCellSize(double size) {
    cell_size = size;
    // 재구성 필요
}

int SpatialHash::getCellCount() const {
    return cells.size();
}

int SpatialHash::getParticleCount() const {
    return particle_to_cell.size();
}

double SpatialHash::getAverageParticlesPerCell() const {
    if (cells.empty()) return 0;
    return static_cast<double>(getParticleCount()) / cells.size();
}

int SpatialHash::getMaxParticlesInCell() const {
    int max_count = 0;
    for (const auto& cell_pair : cells) {
        max_count = std::max(max_count, static_cast<int>(cell_pair.second.size()));
    }
    return max_count;
}

std::pair<int, int> SpatialHash::getCell(const Vec2& position) const {
    int cell_x = static_cast<int>(std::floor((position.x - bounds.x + bounds.width / 2) / cell_size));
    int cell_y = static_cast<int>(std::floor((position.y - bounds.y + bounds.height / 2) / cell_size));
    return {cell_x, cell_y};
}

long long SpatialHash::getCellKey(int cell_x, int cell_y) const {
    // 두 int를 하나의 long long으로 결합
    return (static_cast<long long>(cell_x) << 32) | (cell_y & 0xFFFFFFFF);
}

std::vector<std::pair<int, int>> SpatialHash::getCellsInRange(const Rectangle& range) const {
    std::vector<std::pair<int, int>> result;
    
    Vec2 min_pos = range.getMin();
    Vec2 max_pos = range.getMax();
    
    auto min_cell = getCell(min_pos);
    auto max_cell = getCell(max_pos);
    
    for (int x = min_cell.first; x <= max_cell.first; ++x) {
        for (int y = min_cell.second; y <= max_cell.second; ++y) {
            result.push_back({x, y});
        }
    }
    
    return result;
}

std::vector<std::pair<int, int>> SpatialHash::getCellsInCircle(const Vec2& center, double radius) const {
    std::vector<std::pair<int, int>> result;
    
    // 원을 포함하는 사각형의 셀들을 찾음
    Rectangle bounding_box(center.x, center.y, radius * 2, radius * 2);
    auto cells_in_box = getCellsInRange(bounding_box);
    
    // 실제로 원과 교차하는 셀만 필터링
    double radius_squared = radius * radius;
    for (const auto& cell : cells_in_box) {
        Vec2 cell_center(
            bounds.x - bounds.width / 2 + (cell.first + 0.5) * cell_size,
            bounds.y - bounds.height / 2 + (cell.second + 0.5) * cell_size
        );
        
        if (cell_center.distanceSquaredTo(center) < radius_squared + cell_size * cell_size) {
            result.push_back(cell);
        }
    }
    
    return result;
}

// ==================== UniformGrid 구현 ====================

UniformGrid::UniformGrid(int grid_width, int grid_height, double cell_size)
    : grid_width(grid_width), grid_height(grid_height), cell_size(cell_size)
{
    grid.resize(grid_height);
    for (int y = 0; y < grid_height; ++y) {
        grid[y].resize(grid_width);
    }
}

UniformGrid::~UniformGrid() {
}

void UniformGrid::insert(Particle* particle) {
    auto cell = worldToGrid(particle->getPosition());
    if (isValidCell(cell.first, cell.second)) {
        grid[cell.second][cell.first].push_back(particle);
    }
}

void UniformGrid::insertAll(std::vector<Particle>& particles) {
    for (auto& p : particles) {
        if (p.isAlive()) {
            insert(&p);
        }
    }
}

void UniformGrid::insertAll(ParticleCollection& collection) {
    for (auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            insert(&p);
        }
    }
}

void UniformGrid::clear() {
    for (auto& row : grid) {
        for (auto& cell : row) {
            cell.clear();
        }
    }
}

std::vector<Particle*> UniformGrid::query(const Rectangle& range) const {
    std::vector<Particle*> result;
    auto cells = getCellsInRange(range);
    
    for (const auto& cell : cells) {
        if (isValidCell(cell.first, cell.second)) {
            for (Particle* p : grid[cell.second][cell.first]) {
                if (range.contains(p->getPosition())) {
                    result.push_back(p);
                }
            }
        }
    }
    
    return result;
}

std::vector<Particle*> UniformGrid::queryCircle(const Vec2& center, double radius) const {
    std::vector<Particle*> result;
    double radius_squared = radius * radius;
    
    Rectangle bounding_box(center.x, center.y, radius * 2, radius * 2);
    auto cells = getCellsInRange(bounding_box);
    
    for (const auto& cell : cells) {
        if (isValidCell(cell.first, cell.second)) {
            for (Particle* p : grid[cell.second][cell.first]) {
                if (p->getPosition().distanceSquaredTo(center) < radius_squared) {
                    result.push_back(p);
                }
            }
        }
    }
    
    return result;
}

std::vector<Particle*> UniformGrid::getCell(int x, int y) const {
    if (isValidCell(x, y)) {
        return grid[y][x];
    }
    return std::vector<Particle*>();
}

void UniformGrid::findPotentialCollisions(
    std::vector<std::pair<Particle*, Particle*>>& collisions) const {
    
    for (int y = 0; y < grid_height; ++y) {
        for (int x = 0; x < grid_width; ++x) {
            const auto& particles = grid[y][x];
            
            // 같은 셀 내 충돌
            for (size_t i = 0; i < particles.size(); ++i) {
                for (size_t j = i + 1; j < particles.size(); ++j) {
                    collisions.push_back({particles[i], particles[j]});
                }
            }
            
            // 인접 셀과의 충돌 (중복 방지를 위해 오른쪽, 아래, 대각선만 체크)
            if (x + 1 < grid_width) {
                for (Particle* p1 : particles) {
                    for (Particle* p2 : grid[y][x + 1]) {
                        collisions.push_back({p1, p2});
                    }
                }
            }
            if (y + 1 < grid_height) {
                for (Particle* p1 : particles) {
                    for (Particle* p2 : grid[y + 1][x]) {
                        collisions.push_back({p1, p2});
                    }
                }
            }
            if (x + 1 < grid_width && y + 1 < grid_height) {
                for (Particle* p1 : particles) {
                    for (Particle* p2 : grid[y + 1][x + 1]) {
                        collisions.push_back({p1, p2});
                    }
                }
            }
            if (x > 0 && y + 1 < grid_height) {
                for (Particle* p1 : particles) {
                    for (Particle* p2 : grid[y + 1][x - 1]) {
                        collisions.push_back({p1, p2});
                    }
                }
            }
        }
    }
}

void UniformGrid::findParticlesNear(Particle* particle, double search_radius,
                                    std::vector<Particle*>& nearby) const {
    nearby = queryCircle(particle->getPosition(), search_radius);
    
    nearby.erase(
        std::remove(nearby.begin(), nearby.end(), particle),
        nearby.end()
    );
}

int UniformGrid::getParticleCount() const {
    int count = 0;
    for (const auto& row : grid) {
        for (const auto& cell : row) {
            count += cell.size();
        }
    }
    return count;
}

int UniformGrid::getNonEmptyCells() const {
    int count = 0;
    for (const auto& row : grid) {
        for (const auto& cell : row) {
            if (!cell.empty()) ++count;
        }
    }
    return count;
}

double UniformGrid::getAverageParticlesPerCell() const {
    int non_empty = getNonEmptyCells();
    if (non_empty == 0) return 0;
    return static_cast<double>(getParticleCount()) / non_empty;
}

int UniformGrid::getMaxParticlesInCell() const {
    int max_count = 0;
    for (const auto& row : grid) {
        for (const auto& cell : row) {
            max_count = std::max(max_count, static_cast<int>(cell.size()));
        }
    }
    return max_count;
}

bool UniformGrid::isValidCell(int x, int y) const {
    return x >= 0 && x < grid_width && y >= 0 && y < grid_height;
}

std::pair<int, int> UniformGrid::worldToGrid(const Vec2& position) const {
    int x = static_cast<int>(std::floor(position.x / cell_size));
    int y = static_cast<int>(std::floor(position.y / cell_size));
    return {x, y};
}

Vec2 UniformGrid::gridToWorld(int x, int y) const {
    return Vec2((x + 0.5) * cell_size, (y + 0.5) * cell_size);
}

std::vector<std::pair<int, int>> UniformGrid::getCellsInRange(const Rectangle& range) const {
    std::vector<std::pair<int, int>> result;
    
    Vec2 min_pos = range.getMin();
    Vec2 max_pos = range.getMax();
    
    auto min_cell = worldToGrid(min_pos);
    auto max_cell = worldToGrid(max_pos);
    
    for (int y = min_cell.second; y <= max_cell.second; ++y) {
        for (int x = min_cell.first; x <= max_cell.first; ++x) {
            if (isValidCell(x, y)) {
                result.push_back({x, y});
            }
        }
    }
    
    return result;
}

// ==================== CollisionDetector 구현 ====================

CollisionDetector::CollisionDetector(Method method)
    : current_method(method),
      bounds(0, 0, 1000, 1000),
      cell_size(50.0),
      capacity(4),
      max_iterations(5),
      position_correction(0.8),
      slop(0.01),
      last_broad_phase_count(0),
      last_narrow_phase_count(0),
      last_collision_count(0),
      last_detection_time(0.0)
{
    quadtree = std::make_unique<QuadTree>(bounds, capacity);
    spatial_hash = std::make_unique<SpatialHash>(cell_size, bounds);
    uniform_grid = std::make_unique<UniformGrid>(20, 20, cell_size);
}

CollisionDetector::~CollisionDetector() {
}

void CollisionDetector::setMethod(Method method) {
    current_method = method;
}

void CollisionDetector::setBounds(const Rectangle& b) {
    bounds = b;
    quadtree = std::make_unique<QuadTree>(bounds, capacity);
    spatial_hash = std::make_unique<SpatialHash>(cell_size, bounds);
}

void CollisionDetector::setCellSize(double size) {
    cell_size = size;
    spatial_hash = std::make_unique<SpatialHash>(cell_size, bounds);
}

void CollisionDetector::setCapacity(int cap) {
    capacity = cap;
    quadtree = std::make_unique<QuadTree>(bounds, capacity);
}

void CollisionDetector::detectCollisions(ParticleCollection& collection,
                                        std::vector<CollisionPair>& collisions) {
    auto start_time = std::chrono::high_resolution_clock::now();
    
    collisions.clear();
    
    // Broad phase
    std::vector<std::pair<Particle*, Particle*>> pairs;
    broadPhase(collection, pairs);
    last_broad_phase_count = pairs.size();
    
    // Narrow phase
    narrowPhase(pairs, collisions);
    last_narrow_phase_count = collisions.size();
    
    // Resolve collisions
    for (int iter = 0; iter < max_iterations; ++iter) {
        resolveCollisions(collisions);
    }
    
    last_collision_count = collisions.size();
    
    auto end_time = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end_time - start_time;
    last_detection_time = elapsed.count();
}

void CollisionDetector::detectCollisions(std::vector<Particle>& particles,
                                        std::vector<CollisionPair>& collisions) {
    ParticleCollection collection;
    for (auto& p : particles) {
        collection.addParticle(std::move(p));
    }
    detectCollisions(collection, collisions);
}

void CollisionDetector::broadPhase(ParticleCollection& collection,
                                   std::vector<std::pair<Particle*, Particle*>>& pairs) {
    pairs.clear();
    
    switch (current_method) {
        case Method::BRUTE_FORCE:
            bruteForceBroadPhase(collection.getParticles(), pairs);
            break;
            
        case Method::QUADTREE:
            quadtree->clear();
            quadtree->insertAll(collection);
            quadtree->findPotentialCollisions(pairs);
            break;
            
        case Method::SPATIAL_HASH:
            spatial_hash->clear();
            spatial_hash->rebuild(collection);
            spatial_hash->findPotentialCollisions(pairs);
            break;
            
        case Method::UNIFORM_GRID:
            uniform_grid->clear();
            uniform_grid->insertAll(collection);
            uniform_grid->findPotentialCollisions(pairs);
            break;
    }
}

void CollisionDetector::narrowPhase(
    const std::vector<std::pair<Particle*, Particle*>>& pairs,
    std::vector<CollisionPair>& collisions) {
    
    for (const auto& pair : pairs) {
        if (checkCollision(pair.first, pair.second)) {
            CollisionPair collision(pair.first, pair.second);
            if (collision.isColliding()) {
                collisions.push_back(collision);
            }
        }
    }
}

void CollisionDetector::resolveCollisions(std::vector<CollisionPair>& collisions) {
    for (auto& collision : collisions) {
        // 임펄스 적용
        Vec2 impulse = collision.computeImpulse();
        
        if (!collision.p1->isStatic()) {
            collision.p1->applyImpulse(impulse * -1.0);
        }
        if (!collision.p2->isStatic()) {
            collision.p2->applyImpulse(impulse);
        }
        
        // 위치 보정
        collision.resolvePosition(position_correction, slop);
    }
}

void CollisionDetector::bruteForceBroadPhase(
    std::vector<Particle>& particles,
    std::vector<std::pair<Particle*, Particle*>>& pairs) {
    
    for (size_t i = 0; i < particles.size(); ++i) {
        for (size_t j = i + 1; j < particles.size(); ++j) {
            if (particles[i].isAlive() && particles[j].isAlive()) {
                pairs.push_back({&particles[i], &particles[j]});
            }
        }
    }
}

void CollisionDetector::rebuildSpatialStructure(ParticleCollection& collection) {
    switch (current_method) {
        case Method::QUADTREE:
            quadtree->rebuild(collection);
            break;
        case Method::SPATIAL_HASH:
            spatial_hash->rebuild(collection);
            break;
        case Method::UNIFORM_GRID:
            uniform_grid->clear();
            uniform_grid->insertAll(collection);
            break;
        default:
            break;
    }
}

bool CollisionDetector::checkCollision(Particle* p1, Particle* p2) const {
    return p1->intersects(*p2);
}

// ==================== SpatialQuery 구현 ====================

std::vector<Particle*> SpatialQuery::inRectangle(
    ParticleCollection& collection, const Rectangle& rect) {
    
    std::vector<Particle*> result;
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && rect.contains(p.getPosition())) {
            result.push_back(&p);
        }
    }
    return result;
}

std::vector<Particle*> SpatialQuery::inCircle(
    ParticleCollection& collection, const Vec2& center, double radius) {
    
    std::vector<Particle*> result;
    double radius_squared = radius * radius;
    
    for (auto& p : collection.getParticles()) {
        if (p.isAlive() && 
            p.getPosition().distanceSquaredTo(center) < radius_squared) {
            result.push_back(&p);
        }
    }
    return result;
}

std::vector<Particle*> SpatialQuery::kNearest(
    ParticleCollection& collection, const Vec2& point, int k) {
    
    std::vector<ParticleDistance> distances;
    
    for (auto& p : collection.getParticles()) {
        if (p.isAlive()) {
            double dist = p.getPosition().distanceSquaredTo(point);
            distances.push_back({&p, dist});
        }
    }
    
    std::partial_sort(distances.begin(), 
                     distances.begin() + std::min(k, static_cast<int>(distances.size())),
                     distances.end());
    
    std::vector<Particle*> result;
    for (int i = 0; i < k && i < static_cast<int>(distances.size()); ++i) {
        result.push_back(distances[i].particle);
    }
    
    return result;
}

std::vector<Particle*> SpatialQuery::withinDistance(
    ParticleCollection& collection, const Vec2& point, double distance) {
    
    return inCircle(collection, point, distance);
}

Particle* SpatialQuery::raycast(
    ParticleCollection& collection, const Vec2& origin,
    const Vec2& direction, double max_distance) {
    
    Particle* closest = nullptr;
    double closest_distance = max_distance > 0 ? max_distance : std::numeric_limits<double>::max();
    
    for (auto& p : collection.getParticles()) {
        if (!p.isAlive()) continue;
        
        double hit_distance;
        if (rayIntersectsParticle(origin, direction, p, hit_distance)) {
            if (hit_distance < closest_distance) {
                closest_distance = hit_distance;
                closest = &p;
            }
        }
    }
    
    return closest;
}

bool SpatialQuery::rayIntersectsParticle(
    const Vec2& ray_origin, const Vec2& ray_direction,
    const Particle& particle, double& hit_distance) {
    
    Vec2 to_particle = particle.getPosition() - ray_origin;
    double proj = to_particle.dot(ray_direction.normalized());
    
    if (proj < 0) return false;  // 뒤에 있음
    
    Vec2 closest_point = ray_origin + ray_direction.normalized() * proj;
    double dist_squared = closest_point.distanceSquaredTo(particle.getPosition());
    double radius_squared = particle.getRadius() * particle.getRadius();
    
    if (dist_squared <= radius_squared) {
        hit_distance = proj - std::sqrt(radius_squared - dist_squared);
        return true;
    }
    
    return false;
}