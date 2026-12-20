#define GL_SILENCE_DEPRECATION
#ifdef __APPLE__
#include <GLUT/glut.h>
#else
#include <GL/glut.h>
#endif
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <vector>


const float PI = 3.14159265f;
const float ROAD = 9.0f;          // Half-width of each ground-level road.
const float STOP = -15.5f;        // A vehicle must not cross this position unless its signal is green.
const float CLEAR = 14.5f;        // The junction is clear when a vehicle's rear has passed this coordinate.
const float FAR_END = 200.0f;      // Vehicles are recycled after they travel beyond the visible area.
const float GAP = 2.2f;           // Minimum space kept between two vehicles in the same lane.
const float FLY_ANGLE = -25.0f, FLY_Z = 11.0f;


float minGreen = 6, maxGreen = 18, perCar = 0.8f, yellowTime = 3, allRedTime = 1.5f;

// Simulation data and shared settings
enum Type { CAR, BUS, TRUCK, BIKE, AMBULANCE, FIRE };
struct Vehicle { float front, len, speed, maxSpeed; Type type; int color; };
enum Phase { GREEN, YELLOW, ALL_RED };
struct Building { float x, y, w, d, h; };
struct TreeSpot { float x, y; };

// Approach order: West, South, East, North. Each approach has two lanes.
std::vector<Vehicle> ground[4][2]; // Ground traffic, stored separately for each approach and lane.
std::vector<Vehicle> fly[2]; // Two independent flyover directions.
std::vector<Building> buildings;
std::vector<TreeSpot> trees;       // Extra trees that fill the empty city blocks.

Phase phase = GREEN;
int axis = 1; // 1 means North-South has priority; 0 means East-West.
float phaseT = 0, greenTime = 10, emergencyTimer = 40;
int emRoad = -1, passed = 0; // emRoad is -1 when no emergency vehicle is active.
Type emType = AMBULANCE;
bool night = false, paused = false;
float yaw = 40, pitch = 48, dist = 112, curYaw = 40, curPitch = 48, curDist = 112;
int winW = 1400, winH = 850, lastMs = 0;

// Return a random floating-point value between the supplied limits.
float rnd(float a, float b) { return a + (b - a) * (rand() % 1000) / 999.0f; }

// Vehicle creation and movement
// Create a vehicle and assign its size, type, colour and normal speed.
Vehicle makeVehicle(float front, bool flyover) {
    Vehicle v;
    int r = rand() % 10;
    v.type = r < 6 ? CAR : r == 6 ? BUS : r == 7 ? TRUCK : BIKE;
    v.len = v.type == BUS ? 9.0f : v.type == TRUCK ? 7.0f : v.type == BIKE ? 2.2f : 4.4f;
    v.front = front;
    v.maxSpeed = flyover ? 16.0f : 11.0f;
    v.speed = v.maxSpeed;
    v.color = rand() % 8;
    return v;
}

// Move vehicles in one lane while respecting the signal and the vehicle ahead.
// Update one lane. The stop line and the vehicle ahead both act as movement limits.
void moveLane(std::vector<Vehicle>& lane, float dt, bool green, bool yellow, bool signalled) {
    for (size_t i = 0; i < lane.size(); ++i) {
        Vehicle& v = lane[i];
        float limit = 1e9f;
        bool before = signalled && v.front <= STOP + 0.001f;
        if (before && yellow) { v.speed = 0; continue; } // This project uses an immediate stop on yellow.
        if (before && !green) limit = STOP;
        if (i > 0) limit = std::min(limit, lane[i - 1].front - lane[i - 1].len - GAP);
        float room = std::max(0.0f, limit - v.front);
        float target = std::min(v.maxSpeed, std::sqrt(2.0f * 9.0f * room)); // smooth braking
        v.speed = std::min(target, v.speed + 6.0f * dt);
        float old = v.front;
        v.front += std::min(room, std::max(v.speed, room > 0.01f ? 0.6f : 0.0f) * dt);
        if (signalled && old <= STOP && v.front > STOP) ++passed;
    }
}

// Remove a vehicle after it leaves the scene, then add a new one at the back of the queue.
void recycle(std::vector<Vehicle>& lane, bool flyover) {
    if (lane.empty() || lane[0].front - lane[0].len <= FAR_END) return;
    bool wasEmergency = lane[0].type >= AMBULANCE;
    lane.erase(lane.begin());
    if (wasEmergency) return;                       // emergency vehicles do not respawn
    float back = lane.empty() ? -FAR_END : lane.back().front - lane.back().len - GAP;
    lane.push_back(makeVehicle(std::min(-FAR_END, back) - rnd(2, 14), flyover));
}

// Insert an ambulance or fire truck into a ground-level queue.
void spawnEmergency(Type t) {
    if (emRoad >= 0) return;
    int road = rand() % 4;
    std::vector<Vehicle>& lane = ground[road][0];
    Vehicle v = makeVehicle(-95, false);
    v.type = t; v.len = t == FIRE ? 8.0f : 5.5f; v.maxSpeed = 14;
    // join behind the last vehicle that is on screen; off-screen ones queue behind it
    size_t pos = 0;
    while (pos < lane.size() && lane[pos].front > -95) ++pos;
    if (pos > 0) v.front = std::min(v.front, lane[pos - 1].front - lane[pos - 1].len - GAP);
    lane.insert(lane.begin() + pos, v);
    for (size_t i = pos + 1; i < lane.size(); ++i)
        lane[i].front = std::min(lane[i].front, lane[i - 1].front - lane[i - 1].len - GAP);
    emRoad = road; emType = t;
}

// Update all four ground-level approaches using the active signal phase.
void updateGroundTraffic(float dt) {
    for (int d = 0; d < 4; ++d)
        for (int l = 0; l < 2; ++l) {
            bool mine = (d % 2) == axis;
            moveLane(ground[d][l], dt, mine && phase == GREEN, mine && phase == YELLOW, true);
            recycle(ground[d][l], false);
        }
    if (emRoad >= 0) {                              // Release emergency priority only after the emergency vehicle clears the junction.
        bool stillComing = false;
        for (const Vehicle& v : ground[emRoad][0])
            if (v.type >= AMBULANCE && v.front - v.len < CLEAR) stillComing = true;
        if (!stillComing) { emRoad = -1; if (phase == GREEN) phaseT = 0; }
    }
}

// Flyover traffic has its own movement update and does not use traffic signals.
void updateFlyoverTraffic(float dt) {
    for (int l = 0; l < 2; ++l) { moveLane(fly[l], dt, true, false, false); recycle(fly[l], true); }
}

// Traffic signal control
// Check whether every ground-level vehicle has completely cleared the intersection.
bool junctionClear() {
    for (int d = 0; d < 4; ++d)
        for (int l = 0; l < 2; ++l)
            for (const Vehicle& v : ground[d][l])
                if (v.front > STOP && v.front - v.len < CLEAR) return false;
    return true;
}

int waiting(int d) {
    int n = 0;
    for (int l = 0; l < 2; ++l)
        for (const Vehicle& v : ground[d][l])
            if (v.front <= STOP && v.front > -75) ++n;
    return n;
}

const char* density(int n) { return n <= 5 ? "LOW" : n <= 10 ? "MEDIUM" : "HIGH"; }

// Calculate green duration from the number of waiting vehicles on the selected axis.
float greenFor(int a) {
    int n = std::max(waiting(a), waiting(a + 2));
    return std::max(minGreen, std::min(maxGreen, minGreen + perCar * n));
}

void setPhase(Phase p) { phase = p; phaseT = 0; }

void startGreen(int a) { axis = a; greenTime = greenFor(a); setPhase(GREEN); }

// Run the signal state machine, including the all-red safety interval.
void updateSignals(float dt) {
    phaseT += dt;
    bool em = emRoad >= 0;
    switch (phase) {
    case GREEN:
        if (em && emRoad % 2 == axis) break;                    // hold for emergency
        if ((em && phaseT >= 2) || phaseT >= greenTime) setPhase(YELLOW);
        break;
    case YELLOW:
        if (phaseT >= yellowTime) setPhase(ALL_RED);
        break;
    case ALL_RED:
        if (phaseT < allRedTime || !junctionClear()) break;     // never release early
        if (em) startGreen(emRoad % 2);
        else startGreen(1 - axis);
        break;
    }
}

// Set up the initial vehicles, buildings and trees.
void initWorld() {
    for (int d = 0; d < 4; ++d)
        for (int l = 0; l < 2; ++l) {
            float f = STOP - rnd(1, 8);
            for (int i = 0; i < 8; ++i) {
                ground[d][l].push_back(makeVehicle(f, false));
                f -= ground[d][l].back().len + rnd(3, 9);
            }
        }
    for (int l = 0; l < 2; ++l)
        for (int i = 0; i < 12; ++i) fly[l].push_back(makeVehicle(180 - i * 32.0f, true));
    float c = std::cos(FLY_ANGLE * PI / 180), s = std::sin(FLY_ANGLE * PI / 180);
    for (int i = -9; i <= 9; ++i)
        for (int j = -9; j <= 9; ++j) {
            float x = i * 22.0f + (i < 0 ? -4 : 4), y = j * 22.0f + (j < 0 ? -4 : 4);
            if (i == 0 || j == 0 || std::fabs(-x * s + y * c) < 16) continue;
            if (rand() % 100 < 30) {                     // Only about 30% of the city blocks get a house.
                Building b = { x, y, rnd(10, 15), rnd(10, 15), rnd(5, 13) };
                if (x > 0 && y < 0) b.h *= 0.6f;         // Keep buildings on the camera-facing side shorter so they do not hide the junction.
                buildings.push_back(b);
                if (rand() % 100 < 50) {                 // A tree beside some houses.
                    TreeSpot t = { x + (rand() % 2 ? 10.0f : -10.0f), y + rnd(-8, 8) };
                    trees.push_back(t);
                }
            } else {                                     // Empty blocks are filled with a small grove of trees.
                int n = 3 + rand() % 3;
                for (int k = 0; k < n; ++k) {
                    TreeSpot t = { x + rnd(-8, 8), y + rnd(-8, 8) };
                    if (std::fabs(-t.x * s + t.y * c) < 8) continue;   // Keep trees clear of the flyover pillars.
                    trees.push_back(t);
                }
            }
        }
    greenTime = greenFor(axis);
}

// Basic drawing helpers
void color(float r, float g, float b, float a = 1) { glColor4f(r, g, b, a); }

void glow(float r, float g, float b) {             // self-lit surface
    GLfloat e[] = { r, g, b, 1 };
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, e);
    glColor3f(r, g, b);
}
void noGlow() { GLfloat e[] = { 0, 0, 0, 1 }; glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, e); }

void box(float x, float y, float z, float sx, float sy, float sz) { // centre x,y ; base z
    glPushMatrix();
    glTranslatef(x, y, z + sz / 2); glScalef(sx, sy, sz); glutSolidCube(1);
    glPopMatrix();
}

void flat(float x1, float y1, float x2, float y2, float z) {
    glNormal3f(0, 0, 1);
    glBegin(GL_QUADS);
    glVertex3f(x1, y1, z); glVertex3f(x2, y1, z); glVertex3f(x2, y2, z); glVertex3f(x1, y2, z);
    glEnd();
}

void ball(float x, float y, float z, float r) {
    glPushMatrix(); glTranslatef(x, y, z); glutSolidSphere(r, 10, 8); glPopMatrix();
}

// Scene objects
void drawTree(float x, float y) {
    color(0.45f, 0.32f, 0.22f); box(x, y, 0, 0.5f, 0.5f, 2.2f);
    color(0.33f, 0.56f, 0.27f); ball(x, y, 3.2f, 1.7f);
}

// Draw the ground, four road approaches, lane markings, crossings and roadside details.
void drawRoads() {
    color(0.80f, 0.72f, 0.60f); flat(-600, -600, 600, 600, 0);        // sandy paving
    for (int d = 0; d < 4; ++d) {          // Draw one road arm, then rotate it to create the other three approaches.
        glPushMatrix(); glRotatef(d * 90.0f, 0, 0, 1);
        color(0.22f, 0.22f, 0.24f); flat(-600, -ROAD, -ROAD, ROAD, 0.03f);
        color(0.95f, 0.93f, 0.88f); flat(-600, -0.6f, -16, 0.6f, 0.06f);   // median
        color(0.95f, 0.95f, 0.95f);
        for (float x = -220; x < -18; x += 7)                             // lane dividers
            for (int k = -1; k <= 1; k += 2) flat(x, k * 4.5f - 0.12f, x + 3.5f, k * 4.5f + 0.12f, 0.07f);
        for (float y = -ROAD + 0.6f; y < ROAD - 0.6f; y += 1.7f) flat(-14, y, -10, y + 0.9f, 0.07f); // zebra
        flat(STOP, -ROAD, STOP + 0.5f, -0.6f, 0.07f);                     // stop line
        for (int k = 0; k < 2; ++k) {                                     // arrows
            float y = -2.5f - 4.0f * k;
            flat(-27, y - 0.2f, -23, y + 0.2f, 0.07f);
            glBegin(GL_TRIANGLES);
            glVertex3f(-23, y - 0.8f, 0.07f); glVertex3f(-21, y, 0.07f); glVertex3f(-23, y + 0.8f, 0.07f);
            glEnd();
        }
        color(0.85f, 0.85f, 0.83f);                                       // plain kerbs
        for (int k = -1; k <= 1; k += 2) box(-110, k * (ROAD + 0.25f), 0, 220, 0.5f, 0.3f);
        for (float x = -205; x < -20; x += 13) drawTree(x, 12.5f);               // roadside trees
        glPopMatrix();
    }
    color(0.22f, 0.22f, 0.24f); flat(-ROAD, -ROAD, ROAD, ROAD, 0.03f);
}

// Draw the surrounding buildings and their windows, then the extra trees.
void drawBuildings() {
    for (const Building& b : buildings) {
        color(0.89f, 0.74f, 0.52f); box(b.x, b.y, 0, b.w, b.d, b.h);
        color(0.96f, 0.92f, 0.83f); box(b.x, b.y, b.h, b.w + 0.6f, b.d + 0.6f, 0.5f);
        if (night) glow(0.95f, 0.78f, 0.35f); else color(0.35f, 0.52f, 0.72f);
        for (float z = 1.2f; z < b.h - 1.5f; z += 2.8f) {
            for (float u = -b.w / 2 + 1.5f; u < b.w / 2 - 1; u += 2.6f) box(b.x + u, b.y, z, 1.1f, b.d + 0.15f, 1.5f);
            for (float u = -b.d / 2 + 1.5f; u < b.d / 2 - 1; u += 2.6f) box(b.x, b.y + u, z, b.w + 0.15f, 1.1f, 1.5f);
        }
        noGlow();
    }
    for (const TreeSpot& t : trees) drawTree(t.x, t.y);
}

// Draw a simple vehicle model facing the positive X direction.
void drawVehicle(const Vehicle& v, float y, float z) {
    static const float paint[8][3] = { {.96f,.96f,.97f}, {.93f,.94f,.95f}, {.72f,.74f,.77f}, {.95f,.95f,.96f},
        {.85f,.36f,.12f}, {.2f,.22f,.26f}, {.55f,.82f,.86f}, {.97f,.97f,.97f} };
    float L = v.len, x = v.front - L / 2, W = v.type == BIKE ? 0.7f : 2.3f;
    const float* p = paint[v.color];
    if (v.type == BIKE) {
        color(0.8f, 0.15f, 0.1f); box(x, y, z + 0.2f, 2.0f, 0.5f, 0.9f);
        color(0.95f, 0.8f, 0.1f); box(x - 0.1f, y, z + 1.1f, 0.5f, 0.5f, 0.8f);
    } else if (v.type == BUS) {
        color(0.55f, 0.82f, 0.86f); box(x, y, z + 0.4f, L, W, 2.0f);
        color(0.15f, 0.2f, 0.27f); box(x, y, z + 1.5f, L - 0.1f, W + 0.05f, 0.7f);
    } else if (v.type == TRUCK) {
        color(0.9f, 0.9f, 0.88f); box(x - 1, y, z + 0.4f, L - 2, W, 2.4f);
        color(0.2f, 0.42f, 0.66f); box(v.front - 0.9f, y, z + 0.4f, 1.8f, W, 1.9f);
    } else {
        bool amb = v.type == AMBULANCE, fire = v.type == FIRE;
        if (fire) color(0.85f, 0.08f, 0.06f); else if (amb) color(1, 1, 1); else color(p[0], p[1], p[2]);
        box(x, y, z + 0.3f, L, W, 1.0f);
        if (amb) box(x - 0.6f, y, z + 1.3f, L * 0.65f, W, 0.9f);
        else { color(0.16f, 0.22f, 0.3f); box(x - 0.3f, y, z + 1.3f, L * 0.5f, W - 0.2f, 0.6f); }
        if (amb || fire) {                                  // flashing beacon
            bool on = (glutGet(GLUT_ELAPSED_TIME) / 180) % 2 == 0;
            glow(on ? 1.0f : 0.1f, 0, on ? 0.1f : 1.0f); box(x + 0.7f, y, z + 2.2f, 0.5f, 1.5f, 0.35f); noGlow();
        }
    }
    if (night) glow(1, 0.95f, 0.7f); else color(0.95f, 0.93f, 0.75f);
    box(v.front, y, z + 0.8f, 0.12f, W * 0.8f, 0.25f);
    noGlow();
    color(0.85f, 0.1f, 0.08f); box(v.front - L, y, z + 0.8f, 0.12f, W * 0.8f, 0.25f);
}

// Draw the elevated bridge first, then its vehicles on the bridge deck.
void drawFlyover() {
    glPushMatrix(); glRotatef(FLY_ANGLE, 0, 0, 1);
    for (int u = 28; u <= 268; u += 20)
        for (int k = -1; k <= 1; k += 2) {
            color(0.9f, 0.89f, 0.86f); box(k * u, 0, 0, 2.2f, 2.8f, FLY_Z - 2);
            box(k * u, 0, FLY_Z - 2, 3, 9, 1);
        }
    color(0.93f, 0.92f, 0.9f); box(0, 0, FLY_Z - 1, 560, 11, 1);        // deck
    color(0.3f, 0.3f, 0.33f); flat(-280, -4.8f, 280, 4.8f, FLY_Z + 0.02f);
    color(0.95f, 0.95f, 0.95f);
    for (float x = -278; x < 278; x += 7) flat(x, -0.12f, x + 3.5f, 0.12f, FLY_Z + 0.05f);
    for (int k = -1; k <= 1; k += 2) {                                   // barriers & railings
        color(0.96f, 0.95f, 0.93f); box(0, k * 5.2f, FLY_Z, 560, 0.5f, 0.7f);
    }
    for (const Vehicle& v : fly[0]) drawVehicle(v, -2.5f, FLY_Z);        // Vehicles in this lane travel from left to right.
    glRotatef(180, 0, 0, 1);
    for (const Vehicle& v : fly[1]) drawVehicle(v, -2.5f, FLY_Z);        // Rotate the model so this lane travels in the opposite direction.
    glPopMatrix();
}

void lampDisc(float x, float y, int lit, int which, float z) {
    float c[3][3] = { {1, 0.08f, 0.05f}, {1, 0.75f, 0}, {0.05f, 0.95f, 0.25f} };
    if (lit == which) glow(c[which][0], c[which][1], c[which][2]);
    else color(c[which][0] * 0.18f, c[which][1] * 0.18f, c[which][2] * 0.18f);
    ball(x, y, z, 0.55f); noGlow();
}

// Draw the four traffic signals.
void drawSignals() {
    for (int d = 0; d < 4; ++d) {
        glPushMatrix(); glRotatef(d * 90.0f, 0, 0, 1);
        int lit = 0;                       // Signal colour index: 0 = red, 1 = yellow, 2 = green.
        if (d % 2 == axis && phase == GREEN) lit = 2;
        if (d % 2 == axis && phase == YELLOW) lit = 1;
        color(0.2f, 0.21f, 0.23f); box(-15.5f, -10.5f, 0, 0.4f, 0.4f, 7); box(-15.5f, -7.5f, 6.7f, 0.25f, 6, 0.25f);
        box(-15.5f, -5, 4.6f, 1, 1.4f, 3.8f);
        for (int i = 0; i < 3; ++i) lampDisc(-16.0f, -5, lit, i, 7.7f - i * 1.15f);
        glPopMatrix();
    }
}

// Draw streetlights and add pools of light when night mode is active.
void drawStreetlights() {
    for (int i = 0; i < 4; ++i)
        for (int r = 0; r < 2; ++r) {
            float a = (i * 90 + 45) * PI / 180, R = r ? 55.0f : 18.0f;
            float x = r ? (i % 2 ? (i == 1 ? -1 : 1) * 11.0f : (i ? -R : R)) : R * std::cos(a);
            float y = r ? (i % 2 ? (i == 1 ? R : -R) : (i ? -11.0f : 11.0f)) : R * std::sin(a);
            color(0.8f, 0.81f, 0.83f); box(x, y, 0, 0.35f, 0.35f, 14);
            if (night) glow(1, 0.93f, 0.65f); else color(0.95f, 0.96f, 0.97f);
            ball(x, y, 14, 0.8f);
            noGlow();
            if (night) {                                   // pool of light on the ground
                glDisable(GL_LIGHTING); glDepthMask(GL_FALSE);
                glBegin(GL_TRIANGLE_FAN);
                color(1, 0.85f, 0.45f, 0.35f); glVertex3f(x, y, 0.15f);
                color(1, 0.85f, 0.45f, 0);
                for (int k = 0; k <= 24; ++k) glVertex3f(x + 10 * std::cos(k * PI / 12), y + 10 * std::sin(k * PI / 12), 0.15f);
                glEnd();
                glDepthMask(GL_TRUE); glEnable(GL_LIGHTING);
            }
        }
}

// On-screen information panel
void text(float x, float y, const char* s) {
    glRasterPos2f(x, y);
    for (; *s; ++s) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, *s);
}

// Display signal state, waiting counts, traffic density and keyboard controls.
void drawDashboard() {
    glDisable(GL_LIGHTING); glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); gluOrtho2D(0, winW, 0, winH);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    float top = winH - 12.0f;
    color(0.05f, 0.08f, 0.12f, 0.82f); flat(12, top - 232, 330, top, 0);
    const char* names[4] = { "West", "South", "East", "North" };
    const char* pn[3] = { "GREEN", "YELLOW", "ALL RED" };
    const char* road = axis ? "North-South" : "East-West";
    char s[160];
    color(0.4f, 0.9f, 1); text(24, top - 22, "SMART TRAFFIC DASHBOARD");
    color(1, 1, 1);
    snprintf(s, sizeof s, "Signal: %s    Road: %s", pn[phase], phase >= ALL_RED ? "none" : road); text(24, top - 44, s);
    float left = phase == GREEN ? greenTime - phaseT : phase == YELLOW ? yellowTime - phaseT
               : allRedTime - phaseT;
    if (phase == GREEN && emRoad >= 0 && emRoad % 2 == axis) snprintf(s, sizeof s, "Countdown: HOLD (emergency)");
    else snprintf(s, sizeof s, "Countdown: %.0f s", std::max(0.0f, std::ceil(left)));
    text(24, top - 62, s);
    for (int d = 0; d < 4; ++d) {
        int n = waiting(d);
        snprintf(s, sizeof s, "%-6s  waiting: %d   density: %s", names[d], n, density(n));
        text(24, top - 84 - d * 18, s);
    }
    snprintf(s, sizeof s, "Vehicles passed: %d", passed); text(24, top - 162, s);
    if (emRoad >= 0) { color(1, 0.4f, 0.3f); snprintf(s, sizeof s, "EMERGENCY: %s from %s", emType == FIRE ? "Fire truck" : "Ambulance", names[emRoad]); }
    else snprintf(s, sizeof s, "Emergency: none");
    text(24, top - 182, s);
    color(0.8f, 0.85f, 0.9f);
    snprintf(s, sizeof s, "Green %.0f-%.0f  Yellow %.0f  All-red %.1f", minGreen, maxGreen, yellowTime, allRedTime); text(24, top - 204, s);
    text(24, top - 222, night ? "Mode: NIGHT" : "Mode: DAY");
    color(0.05f, 0.08f, 0.12f, 0.75f); flat(12, 10, 560, 34, 0);
    color(1, 1, 1);
    text(20, 18, "Arrows rotate/tilt | +/- zoom | N day/night | A ambulance | F fire | Space pause");
    glEnable(GL_DEPTH_TEST);
}

// Rendering and simulation loop
// Render one complete frame of the 3D traffic scene.
void display() {
    if (night) glClearColor(0.04f, 0.06f, 0.12f, 1); else glClearColor(0.72f, 0.83f, 0.93f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glViewport(0, 0, winW, winH);
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); gluPerspective(45, (double)winW / winH, 4, 900);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    glTranslatef(0, 0, -curDist);
    glRotatef(curPitch - 90, 1, 0, 0);
    glRotatef(curYaw, 0, 0, 1);
    GLfloat sun[] = { -0.4f, -0.5f, 0.8f, 0 };
    float a = night ? 0.22f : 0.55f, k = night ? 0.2f : 0.55f;
    GLfloat amb[] = { a, a, night ? 0.36f : a, 1 }, dif[] = { k, k, k * 0.95f, 1 };
    glEnable(GL_LIGHTING);
    glLightfv(GL_LIGHT0, GL_POSITION, sun);
    glLightfv(GL_LIGHT0, GL_AMBIENT, amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, dif);
    drawRoads();
    drawBuildings();
    for (int d = 0; d < 4; ++d)
        for (int l = 0; l < 2; ++l) {
            glPushMatrix(); glRotatef(d * 90.0f, 0, 0, 1);
            for (const Vehicle& v : ground[d][l])
                if (v.front > -215) drawVehicle(v, -2.5f - 4.0f * l, 0);
            glPopMatrix();
        }
    drawSignals();
    drawStreetlights();
    drawFlyover();
    drawDashboard();
    glutSwapBuffers();
}

// Advance all simulation systems by the elapsed time since the previous update.
void step(float dt) {
    updateSignals(dt);
    updateGroundTraffic(dt);
    updateFlyoverTraffic(dt);
    emergencyTimer -= dt;
    if (emergencyTimer <= 0) { spawnEmergency(rand() % 2 ? AMBULANCE : FIRE); emergencyTimer = 50; }
}

// GLUT timer callback: update animation and request the next frame.
void tick(int) {
    int now = glutGet(GLUT_ELAPSED_TIME);
    float dt = std::min(0.05f, (now - lastMs) / 1000.0f);
    lastMs = now;
    if (!paused) step(dt);
    float e = std::min(1.0f, dt * 6);
    curYaw += (yaw - curYaw) * e;
    curPitch += (pitch - curPitch) * e;
    curDist += (dist - curDist) * e;
    glutPostRedisplay();
    glutTimerFunc(16, tick, 0);
}

// Handle keyboard shortcuts for lighting, emergency vehicles and pause/zoom.
void keyboard(unsigned char key, int, int) {
    switch (key) {
    case 27: std::exit(0);
    case 'n': case 'N': night = !night; break;
    case 'a': case 'A': spawnEmergency(AMBULANCE); break;
    case 'f': case 'F': spawnEmergency(FIRE); break;
    case ' ': paused = !paused; break;
    case '+': case '=': dist = std::max(45.0f, dist - 6); break;
    case '-': case '_': dist = std::min(160.0f, dist + 6); break;
    }
}

// Arrow keys rotate and tilt the camera.
void special(int key, int, int) {
    if (key == GLUT_KEY_LEFT) yaw -= 8;
    if (key == GLUT_KEY_RIGHT) yaw += 8;
    if (key == GLUT_KEY_UP) pitch = std::min(85.0f, pitch + 4);
    if (key == GLUT_KEY_DOWN) pitch = std::max(38.0f, pitch - 4);
}

// Keep the viewport dimensions updated when the window is resized.
void reshape(int w, int h) { winW = w; winH = h > 0 ? h : 1; }

// Program entry point: create the OpenGL window and register GLUT callbacks.
int main(int argc, char** argv) {
    std::srand(static_cast<unsigned int>(std::time(nullptr)));
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(winW, winH);
    glutCreateWindow("3D Smart Traffic Control System");
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_NORMALIZE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    initWorld();
    lastMs = glutGet(GLUT_ELAPSED_TIME);
    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(keyboard);
    glutSpecialFunc(special);
    glutTimerFunc(16, tick, 0);
    glutMainLoop();
    return 0;
}