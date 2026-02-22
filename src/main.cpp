#include <SFML/Graphics.hpp>
#include <SFML/Window.hpp>

#include <btBulletDynamicsCommon.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <memory>
#include <sstream>
#include <vector>

namespace {
constexpr float kPi = 3.14159265358979323846f;

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

Vec3 operator+(Vec3 a, Vec3 b) { return Vec3{a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return Vec3{a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, float s) { return Vec3{a.x * s, a.y * s, a.z * s}; }
float Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 Cross(Vec3 a, Vec3 b) {
  return Vec3{
      a.y * b.z - a.z * b.y,
      a.z * b.x - a.x * b.z,
      a.x * b.y - a.y * b.x};
}
float Length(Vec3 v) { return std::sqrt(Dot(v, v)); }
Vec3 Normalize(Vec3 v) {
  float len = Length(v);
  if (len < 1e-6f) return Vec3{0.0f, 0.0f, -1.0f};
  return v * (1.0f / len);
}

struct CameraState {
  Vec3 position{0.0f, 9.0f, 24.0f};
  float yawDeg = -90.0f;
  float pitchDeg = -18.0f;
  float fovDeg = 58.0f;
};

Vec3 CameraForward(const CameraState& cam) {
  float yawRad = cam.yawDeg * (kPi / 180.0f);
  float pitchRad = cam.pitchDeg * (kPi / 180.0f);
  return Normalize(Vec3{
      std::cos(yawRad) * std::cos(pitchRad),
      std::sin(pitchRad),
      std::sin(yawRad) * std::cos(pitchRad)});
}
Vec3 CameraRight(const CameraState& cam) {
  return Normalize(Cross(CameraForward(cam), Vec3{0.0f, 1.0f, 0.0f}));
}
Vec3 CameraUp(const CameraState& cam) {
  return Normalize(Cross(CameraRight(cam), CameraForward(cam)));
}

Vec3 RayDirectionFromMouse(const CameraState& cam, sf::Vector2i mouse, sf::Vector2u viewport) {
  float width = static_cast<float>(viewport.x);
  float height = static_cast<float>(viewport.y);
  float ndcX = (2.0f * (static_cast<float>(mouse.x) + 0.5f) / width) - 1.0f;
  float ndcY = 1.0f - (2.0f * (static_cast<float>(mouse.y) + 0.5f) / height);
  float aspect = width / std::max(1.0f, height);
  float tanHalf = std::tan(0.5f * cam.fovDeg * (kPi / 180.0f));

  Vec3 f = CameraForward(cam);
  Vec3 r = CameraRight(cam);
  Vec3 u = CameraUp(cam);
  return Normalize(f + r * (ndcX * aspect * tanHalf) + u * (ndcY * tanHalf));
}

struct StaticBox {
  Vec3 center{};
  Vec3 size{};
  sf::Color color{};
  btRigidBody* body = nullptr;
  btCollisionShape* shape = nullptr;
  bool drawTop = true;
  int renderPriority = 1;
};

struct VisualBox {
  Vec3 center{};
  Vec3 size{};
  sf::Color color{};
};

struct DynamicCube {
  btRigidBody* body = nullptr;
  btCollisionShape* shape = nullptr;
  float edge = 0.8f;
  sf::Color color{};
};

btVector3 ToBt(Vec3 v) { return btVector3(v.x, v.y, v.z); }

btRigidBody* CreateBody(
    btDiscreteDynamicsWorld* world,
    btCollisionShape* shape,
    float mass,
    Vec3 position,
    float friction,
    float restitution,
    float linearDamping = 0.0f,
    float angularDamping = 0.0f) {
  btTransform t;
  t.setIdentity();
  t.setOrigin(ToBt(position));
  btVector3 inertia(0, 0, 0);
  if (mass > 0.0f) shape->calculateLocalInertia(mass, inertia);
  auto* state = new btDefaultMotionState(t);
  btRigidBody::btRigidBodyConstructionInfo info(mass, state, shape, inertia);
  auto* body = new btRigidBody(info);
  body->setFriction(friction);
  body->setRestitution(restitution);
  body->setDamping(linearDamping, angularDamping);
  body->setSleepingThresholds(0.03f, 0.03f);
  world->addRigidBody(body);
  return body;
}

void DestroyBody(btDiscreteDynamicsWorld* world, btRigidBody* body, btCollisionShape* shape) {
  if (body) {
    world->removeRigidBody(body);
    delete body->getMotionState();
    delete body;
  }
  delete shape;
}

void AddStaticBox(
    btDiscreteDynamicsWorld* world,
    std::vector<StaticBox>& out,
    Vec3 center,
    Vec3 size,
    sf::Color color,
    float friction = 0.95f,
    float restitution = 0.02f,
    bool drawTop = true,
    int renderPriority = 1) {
  auto* shape = new btBoxShape(ToBt(size * 0.5f));
  btRigidBody* body = CreateBody(world, shape, 0.0f, center, friction, restitution);
  out.push_back(StaticBox{center, size, color, body, shape, drawTop, renderPriority});
}

void AddColumn(btDiscreteDynamicsWorld* world, std::vector<StaticBox>& out, Vec3 center, float height) {
  const sf::Color baseColor(190, 182, 156);
  const sf::Color shaftColor(214, 207, 183);
  const sf::Color capColor(180, 171, 146);

  AddStaticBox(world, out, Vec3{center.x, center.y + 0.20f, center.z}, Vec3{1.55f, 0.40f, 1.55f}, baseColor);
  AddStaticBox(world, out, Vec3{center.x, center.y + 0.60f + height * 0.5f, center.z}, Vec3{0.75f, height, 0.75f}, shaftColor);
  AddStaticBox(world, out, Vec3{center.x, center.y + 1.02f + height, center.z}, Vec3{1.75f, 0.42f, 1.75f}, capColor);
}

struct ProjectedPoint {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  bool valid = false;
};

ProjectedPoint Project(const Vec3& worldPos, const CameraState& cam, sf::Vector2u viewport) {
  Vec3 f = CameraForward(cam);
  Vec3 r = CameraRight(cam);
  Vec3 u = CameraUp(cam);

  Vec3 rel = worldPos - cam.position;
  float vx = Dot(rel, r);
  float vy = Dot(rel, u);
  float vz = Dot(rel, f);
  if (vz <= 0.05f) return ProjectedPoint{};

  float width = static_cast<float>(viewport.x);
  float height = static_cast<float>(viewport.y);
  float aspect = width / std::max(1.0f, height);
  float tanHalf = std::tan(0.5f * cam.fovDeg * (kPi / 180.0f));

  float ndcX = vx / (vz * tanHalf * aspect);
  float ndcY = vy / (vz * tanHalf);
  float sx = (ndcX * 0.5f + 0.5f) * width;
  float sy = (0.5f - ndcY * 0.5f) * height;
  return ProjectedPoint{sx, sy, vz, true};
}

struct Tri {
  sf::Vertex v0;
  sf::Vertex v1;
  sf::Vertex v2;
  float depth = 0.0f;
};

struct Star {
  float x = 0.0f;
  float y = 0.0f;
  float size = 1.0f;
  float twinkle = 1.0f;
};

struct Planet {
  float x = 0.0f;
  float y = 0.0f;
  float r = 1.0f;
  sf::Color color{};
  bool ring = false;
};

sf::Color Shade(sf::Color c, float factor) {
  factor = std::clamp(factor, 0.2f, 1.0f);
  auto mul = [factor](sf::Uint8 v) { return static_cast<sf::Uint8>(std::min(255.0f, v * factor)); };
  return sf::Color(mul(c.r), mul(c.g), mul(c.b));
}

sf::Color MarbleColor(float x, float z) {
  float n1 = std::sin(x * 0.42f + z * 0.18f);
  float n2 = std::sin(z * 0.55f - x * 0.23f);
  float n3 = std::sin((x + z) * 0.14f);
  float vein = 0.5f + 0.5f * (0.55f * n1 + 0.30f * n2 + 0.15f * n3);
  sf::Uint8 r = static_cast<sf::Uint8>(52 + vein * 42.0f);
  sf::Uint8 g = static_cast<sf::Uint8>(78 + vein * 62.0f);
  sf::Uint8 b = static_cast<sf::Uint8>(128 + vein * 98.0f);
  return sf::Color(r, g, b);
}

void EmitBoxTriangles(
    const btTransform& t,
    Vec3 halfExtents,
    sf::Color color,
    const CameraState& cam,
    sf::Vector2u viewport,
    std::vector<Tri>& out,
    bool drawTop = true) {
  const Vec3 local[8] = {
      {-halfExtents.x, -halfExtents.y, -halfExtents.z},
      {halfExtents.x, -halfExtents.y, -halfExtents.z},
      {halfExtents.x, halfExtents.y, -halfExtents.z},
      {-halfExtents.x, halfExtents.y, -halfExtents.z},
      {-halfExtents.x, -halfExtents.y, halfExtents.z},
      {halfExtents.x, -halfExtents.y, halfExtents.z},
      {halfExtents.x, halfExtents.y, halfExtents.z},
      {-halfExtents.x, halfExtents.y, halfExtents.z}};

  Vec3 world[8];
  for (int i = 0; i < 8; ++i) {
    btVector3 p = t * btVector3(local[i].x, local[i].y, local[i].z);
    world[i] = Vec3{static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
  }

  const int faces[6][4] = {
      {4, 5, 6, 7}, {1, 0, 3, 2}, {0, 4, 7, 3},
      {5, 1, 2, 6}, {3, 7, 6, 2}, {0, 1, 5, 4}};

  const Vec3 lightDir = Normalize(Vec3{0.45f, 1.0f, 0.35f});
  for (int fi = 0; fi < 6; ++fi) {
    if (!drawTop && fi == 4) {
      continue;
    }
    const auto& fidx = faces[fi];
    Vec3 a = world[fidx[0]];
    Vec3 b = world[fidx[1]];
    Vec3 c = world[fidx[2]];
    Vec3 n = Normalize(Cross(b - a, c - a));
    Vec3 d = world[fidx[3]];
    Vec3 faceCenter = (a + b + c + d) * 0.25f;
    Vec3 toCam = cam.position - faceCenter;
    if (Dot(n, toCam) <= 0.0f) continue;
    float lit = 0.35f + 0.65f * std::max(0.0f, Dot(n, lightDir));
    sf::Color shaded = Shade(color, lit);

    ProjectedPoint p0 = Project(world[fidx[0]], cam, viewport);
    ProjectedPoint p1 = Project(world[fidx[1]], cam, viewport);
    ProjectedPoint p2 = Project(world[fidx[2]], cam, viewport);
    ProjectedPoint p3 = Project(world[fidx[3]], cam, viewport);
    if (!(p0.valid && p1.valid && p2.valid && p3.valid)) continue;

    Tri t1{
        sf::Vertex(sf::Vector2f(p0.x, p0.y), shaded),
        sf::Vertex(sf::Vector2f(p1.x, p1.y), shaded),
        sf::Vertex(sf::Vector2f(p2.x, p2.y), shaded),
        (p0.z + p1.z + p2.z) / 3.0f};
    Tri t2{
        sf::Vertex(sf::Vector2f(p0.x, p0.y), shaded),
        sf::Vertex(sf::Vector2f(p2.x, p2.y), shaded),
        sf::Vertex(sf::Vector2f(p3.x, p3.y), shaded),
        (p0.z + p2.z + p3.z) / 3.0f};
    out.push_back(t1);
    out.push_back(t2);
  }
}

void EmitTopFaceTriangles(
    Vec3 center,
    Vec3 size,
    sf::Color color,
    const CameraState& cam,
    sf::Vector2u viewport,
    std::vector<Tri>& out) {
  const float hx = size.x * 0.5f;
  const float hy = size.y * 0.5f;
  const float hz = size.z * 0.5f;
  const Vec3 p0{center.x - hx, center.y + hy, center.z - hz};
  const Vec3 p1{center.x + hx, center.y + hy, center.z - hz};
  const Vec3 p2{center.x + hx, center.y + hy, center.z + hz};
  const Vec3 p3{center.x - hx, center.y + hy, center.z + hz};

  ProjectedPoint q0 = Project(p0, cam, viewport);
  ProjectedPoint q1 = Project(p1, cam, viewport);
  ProjectedPoint q2 = Project(p2, cam, viewport);
  ProjectedPoint q3 = Project(p3, cam, viewport);
  if (!(q0.valid && q1.valid && q2.valid && q3.valid)) return;

  sf::Color shaded = Shade(color, 0.90f);
  Tri t1{
      sf::Vertex(sf::Vector2f(q0.x, q0.y), shaded),
      sf::Vertex(sf::Vector2f(q1.x, q1.y), shaded),
      sf::Vertex(sf::Vector2f(q2.x, q2.y), shaded),
      (q0.z + q1.z + q2.z) / 3.0f};
  Tri t2{
      sf::Vertex(sf::Vector2f(q0.x, q0.y), shaded),
      sf::Vertex(sf::Vector2f(q2.x, q2.y), shaded),
      sf::Vertex(sf::Vector2f(q3.x, q3.y), shaded),
      (q0.z + q2.z + q3.z) / 3.0f};
  out.push_back(t1);
  out.push_back(t2);
}

void DrawSky(
    sf::RenderWindow& window,
    const std::vector<Star>& stars,
    const std::vector<Planet>& planets,
    float yawDeg,
    float pitchDeg,
    float timeSec) {
  const float width = static_cast<float>(window.getSize().x);
  const float height = static_cast<float>(window.getSize().y);

  sf::VertexArray grad(sf::Quads, 4);
  grad[0].position = sf::Vector2f(0.0f, 0.0f);
  grad[1].position = sf::Vector2f(width, 0.0f);
  grad[2].position = sf::Vector2f(width, height);
  grad[3].position = sf::Vector2f(0.0f, height);
  grad[0].color = sf::Color(8, 12, 28);
  grad[1].color = sf::Color(10, 14, 34);
  grad[2].color = sf::Color(2, 3, 9);
  grad[3].color = sf::Color(2, 4, 12);
  window.draw(grad);

  for (const Planet& p : planets) {
    float px = std::fmod(p.x * width + yawDeg * 1.3f + width, width);
    float py = std::clamp(p.y * height + pitchDeg * 0.8f, 20.0f, height * 0.65f);
    sf::CircleShape base(p.r);
    base.setOrigin(p.r, p.r);
    base.setPosition(px, py);
    base.setFillColor(p.color);
    window.draw(base);

    sf::CircleShape shade(p.r * 0.95f);
    shade.setOrigin(p.r * 0.95f, p.r * 0.95f);
    shade.setPosition(px + p.r * 0.22f, py + p.r * 0.12f);
    shade.setFillColor(sf::Color(20, 22, 34, 90));
    window.draw(shade);

    sf::CircleShape highlight(p.r * 0.45f);
    highlight.setOrigin(p.r * 0.45f, p.r * 0.45f);
    highlight.setPosition(px - p.r * 0.28f, py - p.r * 0.22f);
    highlight.setFillColor(sf::Color(245, 245, 255, 65));
    window.draw(highlight);

    sf::CircleShape band(p.r * 0.16f);
    band.setOrigin(p.r * 0.16f, p.r * 0.16f);
    band.setFillColor(sf::Color(255, 255, 255, 35));
    for (int i = -1; i <= 1; ++i) {
      band.setPosition(px + p.r * 0.22f * static_cast<float>(i), py + p.r * 0.12f * static_cast<float>(i));
      window.draw(band);
    }

    if (p.ring) {
      sf::CircleShape ring(p.r * 1.1f, 96);
      ring.setOrigin(p.r * 1.1f, p.r * 1.1f);
      ring.setPosition(px, py);
      ring.setFillColor(sf::Color::Transparent);
      ring.setOutlineThickness(std::max(1.5f, p.r * 0.08f));
      ring.setOutlineColor(sf::Color(210, 192, 160, 150));
      ring.setScale(1.75f, 0.48f);
      ring.setRotation(-18.0f);
      window.draw(ring);
    }
  }

  for (const Star& s : stars) {
    float sx = std::fmod(s.x * width + yawDeg * (3.0f + s.size * 0.2f) + width, width);
    float sy = std::fmod(s.y * height + pitchDeg * (1.2f + s.size * 0.1f) + height, height);
    float pulse = 0.75f + 0.25f * std::sin(timeSec * s.twinkle + s.x * 20.0f);
    sf::Uint8 a = static_cast<sf::Uint8>(140.0f + 110.0f * pulse);
    sf::RectangleShape pixel(sf::Vector2f(s.size, s.size));
    pixel.setPosition(sx, sy);
    pixel.setFillColor(sf::Color(225, 230, 255, a));
    window.draw(pixel);
  }
}
}  // namespace

int main() {
  sf::RenderWindow window(sf::VideoMode(1600, 900), "dice_of_olympus (SFML/Bullet)");
  window.setFramerateLimit(60);

  CameraState cam;
  bool rightMouseLook = false;
  sf::Vector2i lastMousePos(0, 0);
  bool prevLeftDown = false;

  auto broadphase = std::make_unique<btDbvtBroadphase>();
  auto collisionConfig = std::make_unique<btDefaultCollisionConfiguration>();
  auto dispatcher = std::make_unique<btCollisionDispatcher>(collisionConfig.get());
  auto solver = std::make_unique<btSequentialImpulseConstraintSolver>();
  auto world = std::make_unique<btDiscreteDynamicsWorld>(
      dispatcher.get(), broadphase.get(), solver.get(), collisionConfig.get());
  world->setGravity(btVector3(0.0f, -9.81f, 0.0f));
  world->getDispatchInfo().m_useContinuous = true;
  world->getSolverInfo().m_numIterations = 22;
  world->getSolverInfo().m_splitImpulse = true;

  std::vector<StaticBox> staticBoxes;
  staticBoxes.reserve(120);
  const sf::Color floorColor(86, 98, 118);
  const float floorY = -0.10f;
  const float floorThickness = 0.60f;

  AddStaticBox(world.get(), staticBoxes, Vec3{0.0f, floorY, 0.0f}, Vec3{44.0f, floorThickness, 34.0f}, floorColor);
  staticBoxes.back().drawTop = false;
  staticBoxes.back().renderPriority = 0;
  AddStaticBox(world.get(), staticBoxes, Vec3{0.0f, floorY + 0.31f, -16.6f}, Vec3{44.0f, 0.3f, 1.2f}, sf::Color(118, 126, 144), 0.95f, 0.02f, true, 0);
  AddStaticBox(world.get(), staticBoxes, Vec3{0.0f, floorY + 0.31f, 16.6f}, Vec3{44.0f, 0.3f, 1.2f}, sf::Color(118, 126, 144), 0.95f, 0.02f, true, 0);
  AddStaticBox(world.get(), staticBoxes, Vec3{-21.6f, floorY + 0.31f, 0.0f}, Vec3{1.2f, 0.3f, 34.0f}, sf::Color(118, 126, 144), 0.95f, 0.02f, true, 0);
  AddStaticBox(world.get(), staticBoxes, Vec3{21.6f, floorY + 0.31f, 0.0f}, Vec3{1.2f, 0.3f, 34.0f}, sf::Color(118, 126, 144), 0.95f, 0.02f, true, 0);

  for (float z : {-9.0f, 9.0f}) {
    for (float x : {-15.5f, -10.5f, -5.5f, 5.5f, 10.5f, 15.5f}) {
      AddColumn(world.get(), staticBoxes, Vec3{x, 0.0f, z}, 4.4f);
      staticBoxes[staticBoxes.size() - 1].renderPriority = 2;
      staticBoxes[staticBoxes.size() - 2].renderPriority = 2;
      staticBoxes[staticBoxes.size() - 3].renderPriority = 2;
    }
  }

  std::vector<VisualBox> marbleTiles;
  marbleTiles.reserve(420);
  for (float x = -20.0f; x <= 20.0f; x += 2.0f) {
    for (float z = -15.0f; z <= 15.0f; z += 2.0f) {
      marbleTiles.push_back(VisualBox{
          Vec3{x, floorY + floorThickness * 0.5f + 0.035f, z},
          Vec3{2.05f, 0.01f, 2.05f},
          MarbleColor(x, z)});
    }
  }

  std::vector<Star> stars;
  stars.reserve(260);
  for (int i = 0; i < 260; ++i) {
    stars.push_back(Star{
        static_cast<float>(std::rand()) / static_cast<float>(RAND_MAX),
        static_cast<float>(std::rand()) / static_cast<float>(RAND_MAX),
        1.0f + static_cast<float>(std::rand() % 3),
        1.0f + static_cast<float>(std::rand() % 6)});
  }
  const std::vector<Planet> planets = {
      Planet{0.16f, 0.24f, 48.0f, sf::Color(116, 126, 152, 220), true},
      Planet{0.81f, 0.33f, 34.0f, sf::Color(166, 122, 110, 200), false},
      Planet{0.67f, 0.15f, 21.0f, sf::Color(122, 170, 176, 210), false}};

  std::deque<DynamicCube> cubes;
  const std::size_t maxCubes = 1200;
  const float cubeEdge = 0.8f;
  const float cubeMass = 0.18f;
  const float launchImpulse = 6.2f;

  sf::Clock frameClock;
  sf::Clock appClock;
  float titleAccumulator = 0.0f;

  while (window.isOpen()) {
    sf::Event event{};
    while (window.pollEvent(event)) {
      if (event.type == sf::Event::Closed) window.close();
      if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Right) {
        rightMouseLook = true;
        lastMousePos = sf::Mouse::getPosition(window);
      }
      if (event.type == sf::Event::MouseButtonReleased && event.mouseButton.button == sf::Mouse::Right) {
        rightMouseLook = false;
      }
      if (event.type == sf::Event::KeyPressed && event.key.code == sf::Keyboard::R) {
        for (auto& cube : cubes) DestroyBody(world.get(), cube.body, cube.shape);
        cubes.clear();
      }
      if (event.type == sf::Event::MouseWheelScrolled) {
        cam.fovDeg -= event.mouseWheelScroll.delta * 3.0f;
        cam.fovDeg = std::clamp(cam.fovDeg, 28.0f, 90.0f);
      }
    }

    float dt = std::min(frameClock.restart().asSeconds(), 1.0f / 30.0f);

    if (rightMouseLook) {
      sf::Vector2i now = sf::Mouse::getPosition(window);
      sf::Vector2i delta = now - lastMousePos;
      lastMousePos = now;
      cam.yawDeg += delta.x * 0.18f;
      cam.pitchDeg -= delta.y * 0.18f;
      cam.pitchDeg = std::clamp(cam.pitchDeg, -80.0f, 80.0f);
    }

    Vec3 forward = CameraForward(cam);
    Vec3 right = CameraRight(cam);
    const float speed = 10.0f * dt;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::W)) cam.position = cam.position + forward * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::S)) cam.position = cam.position - forward * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::A)) cam.position = cam.position - right * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::D)) cam.position = cam.position + right * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)) cam.position = cam.position + forward * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)) cam.position = cam.position - forward * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)) cam.position = cam.position - right * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right)) cam.position = cam.position + right * speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::J)) cam.yawDeg -= 55.0f * dt;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::L)) cam.yawDeg += 55.0f * dt;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::I)) cam.pitchDeg += 55.0f * dt;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::K)) cam.pitchDeg -= 55.0f * dt;
    cam.pitchDeg = std::clamp(cam.pitchDeg, -80.0f, 80.0f);
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Q)) cam.position.y -= speed;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::E)) cam.position.y += speed;

    bool leftDown = sf::Mouse::isButtonPressed(sf::Mouse::Left);
    bool fireFromMouse = leftDown && !prevLeftDown;
    bool fireFromKey = sf::Keyboard::isKeyPressed(sf::Keyboard::F);
    if (fireFromMouse || fireFromKey) {
      sf::Vector2i mouse = sf::Mouse::getPosition(window);
      Vec3 rayDir = fireFromKey ? CameraForward(cam) : RayDirectionFromMouse(cam, mouse, window.getSize());
      Vec3 spawnPos = cam.position + rayDir * 2.6f;
      if (spawnPos.y < 3.0f) spawnPos.y = 3.0f;

      auto* shape = new btBoxShape(btVector3(cubeEdge * 0.5f, cubeEdge * 0.5f, cubeEdge * 0.5f));
      btRigidBody* body = CreateBody(world.get(), shape, cubeMass, spawnPos, 0.75f, 0.15f, 0.18f, 0.32f);
      body->setRollingFriction(0.03f);
      body->setSpinningFriction(0.03f);
      body->setCcdMotionThreshold(cubeEdge * 0.25f);
      body->setCcdSweptSphereRadius(cubeEdge * 0.18f);
      body->applyCentralImpulse(ToBt(rayDir * launchImpulse));

      sf::Color color(
          static_cast<sf::Uint8>(220 + std::rand() % 36),
          static_cast<sf::Uint8>(80 + std::rand() % 80),
          static_cast<sf::Uint8>(80 + std::rand() % 80));
      cubes.push_back(DynamicCube{body, shape, cubeEdge, color});
      if (cubes.size() > maxCubes) {
        DestroyBody(world.get(), cubes.front().body, cubes.front().shape);
        cubes.pop_front();
      }
    }
    prevLeftDown = leftDown;

    world->stepSimulation(dt, 12, 1.0f / 180.0f);

    std::vector<Tri> baseTris;
    std::vector<Tri> columnTris;
    std::vector<Tri> marbleTris;
    std::vector<Tri> cubeTris;
    baseTris.reserve(staticBoxes.size() * 10);
    columnTris.reserve(staticBoxes.size() * 10);
    marbleTris.reserve(marbleTiles.size() * 2);
    cubeTris.reserve(cubes.size() * 12);

    for (const auto& s : staticBoxes) {
      btTransform t;
      t.setIdentity();
      t.setOrigin(ToBt(s.center));
      if (s.renderPriority >= 2) {
        EmitBoxTriangles(t, s.size * 0.5f, s.color, cam, window.getSize(), columnTris, s.drawTop);
      } else {
        EmitBoxTriangles(t, s.size * 0.5f, s.color, cam, window.getSize(), baseTris, s.drawTop);
      }
    }

    for (const auto& tile : marbleTiles) {
      EmitTopFaceTriangles(tile.center, tile.size, tile.color, cam, window.getSize(), marbleTris);
    }

    for (const auto& cube : cubes) {
      btTransform t;
      cube.body->getMotionState()->getWorldTransform(t);
      EmitBoxTriangles(t, Vec3{cube.edge * 0.5f, cube.edge * 0.5f, cube.edge * 0.5f}, cube.color, cam, window.getSize(), cubeTris, true);
    }

    auto triSort = [](const Tri& a, const Tri& b) { return a.depth > b.depth; };
    std::sort(baseTris.begin(), baseTris.end(), triSort);
    std::sort(marbleTris.begin(), marbleTris.end(), triSort);
    std::sort(columnTris.begin(), columnTris.end(), triSort);
    std::sort(cubeTris.begin(), cubeTris.end(), triSort);

    auto toVertexArray = [](const std::vector<Tri>& tris) {
      sf::VertexArray mesh(sf::Triangles);
      mesh.resize(tris.size() * 3);
      for (std::size_t i = 0; i < tris.size(); ++i) {
        mesh[i * 3 + 0] = tris[i].v0;
        mesh[i * 3 + 1] = tris[i].v1;
        mesh[i * 3 + 2] = tris[i].v2;
      }
      return mesh;
    };

    sf::VertexArray baseMesh = toVertexArray(baseTris);
    sf::VertexArray marbleMesh = toVertexArray(marbleTris);
    sf::VertexArray columnMesh = toVertexArray(columnTris);
    sf::VertexArray cubeMesh = toVertexArray(cubeTris);

    const float tsec = appClock.getElapsedTime().asSeconds();
    window.clear(sf::Color(3, 6, 16));
    DrawSky(window, stars, planets, cam.yawDeg, cam.pitchDeg, tsec);
    window.draw(baseMesh);
    window.draw(marbleMesh);
    window.draw(columnMesh);
    window.draw(cubeMesh);

    sf::RectangleShape hudBg(sf::Vector2f(700.0f, 40.0f));
    hudBg.setFillColor(sf::Color(0, 0, 0, 140));
    hudBg.setPosition(12.0f, 12.0f);
    window.draw(hudBg);
    window.display();

    titleAccumulator += dt;
    if (titleAccumulator > 0.2f) {
      std::ostringstream oss;
      oss << "dice_of_olympus | Cubes " << cubes.size() << "/" << maxCubes
          << " | LMB throw | F throw forward | Wheel zoom | RMB or IJKL rotate | WASD/QE + Arrows move | R reset";
      window.setTitle(oss.str());
      titleAccumulator = 0.0f;
    }
  }

  for (auto& cube : cubes) DestroyBody(world.get(), cube.body, cube.shape);
  cubes.clear();
  for (auto& s : staticBoxes) DestroyBody(world.get(), s.body, s.shape);
  staticBoxes.clear();
  return 0;
}
