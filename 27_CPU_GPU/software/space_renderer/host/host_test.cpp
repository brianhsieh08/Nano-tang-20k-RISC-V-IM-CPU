// host_test.cpp -- PC tests for main.cpp (not part of the FPGA image).
//
// main.cpp is compiled right into this file with HOST_TEST set, so its gpu_*
// calls draw into a picture (host_gpu.cpp) and ard_getc() reads bytes the test
// queues up. Checks:
//   1. rotations: right/up/forward stay length 1, perpendicular, right = up x forward
//   2. packets:   the Arduino's packet_writer.h -> parseFromArduino() gives back what was sent,
//                 and recovers after garbage or a cut-off packet
//   3. drawing:   screenshots of the demo ship and a few test scenes
//   4. fuzz:      thousands of random scenes (run_host.sh also runs this under
//                 the sanitizers, which catch any integer overflow)
#define HOST_TEST
#include "../main.cpp"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "packet_writer.h"

// a test scene (main.cpp no longer has a demo): the ship 4.5 units ahead, turned by dTheta
static void demoScene(uint8_t dTheta)
{
    camera = Camera();
    meshes[0] = Mesh();
    meshes[0].data = &MESH_DATA[MESH_PLAYER];
    meshes[0].transform.position = Vector3(0, 0, UNIT * 9 / 2);
    meshes[0].transform.setRotation(getRotationMatrixXZ(dTheta));
    meshCount = 1;
}

static int failures = 0;
static void check(bool ok, const char* what)
{
    if (!ok) { printf("FAIL: %s\n", what); failures++; }
}

static uint32_t rng = 12345;
static uint32_t rnd() { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

static void send(uint8_t mesh, int32_t x, int32_t y, int32_t z, uint8_t yw, uint8_t p, uint8_t r)
{
    uint8_t buf[PKT_BYTES];
    make_packet(buf, mesh, x, y, z, yw, p, r);
    host_ard_push(buf, PKT_BYTES);
}
static void send_end() { uint8_t buf[PKT_BYTES]; make_end_frame(buf); host_ard_push(buf, PKT_BYTES); }

static int lit_pixels()
{
    int n = 0;
    for (int y = 0; y < 240; y++)
        for (int x = 0; x < 320; x++)
            n += host_fb[y][x] != 0;
    return n;
}

static bool same(const Vector3& a, const Vector3& b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

static void test_rotations()
{
    int worst_len = 0, worst_dot = 0, worst_cross = 0;
    for (int yw = 0; yw < 256; yw += 5)
        for (int p = 0; p < 256; p += 7)
            for (int r = 0; r < 256; r += 11) {
                Transform t;
                t.setRotation(rotationFromAngles((uint8_t)yw, (uint8_t)p, (uint8_t)r));
                const Vector3* v[3] = { &t.right, &t.up, &t.forward };
                for (int i = 0; i < 3; i++) {
                    worst_len = abs(v[i]->dot(*v[i]) - ONE) > worst_len ? abs(v[i]->dot(*v[i]) - ONE) : worst_len;
                    for (int j = i + 1; j < 3; j++)
                        worst_dot = abs(v[i]->dot(*v[j])) > worst_dot ? abs(v[i]->dot(*v[j])) : worst_dot;
                }
                Vector3 c = t.up.cross(t.forward);
                int e = abs(c.x - t.right.x) + abs(c.y - t.right.y) + abs(c.z - t.right.z);
                worst_cross = e > worst_cross ? e : worst_cross;
            }
    printf("rotations: worst |length-1| %.4f, worst dot %.4f, worst |right - up x forward| %.4f\n",
           worst_len / 16384.0, worst_dot / 16384.0, worst_cross / 16384.0);
    check(worst_len < 200, "right/up/forward are length 1");
    check(worst_dot < 200, "right/up/forward are perpendicular");
    check(worst_cross < 300, "right = up x forward, the demo's orthonormalize() convention");

    // rotationFromAngles is the three rotation matrices multiplied out by hand:
    // it has to give the same numbers as actually multiplying them
    int worst_match = 0;
    for (int yw = 0; yw < 256; yw += 3)
        for (int p = 0; p < 256; p += 5)
            for (int r = 0; r < 256; r += 7) {
                Matrix fast = rotationFromAngles((uint8_t)yw, (uint8_t)p, (uint8_t)r);
                Matrix full = getRotationMatrixXY((uint8_t)r) * getRotationMatrixYZ((uint8_t)p)
                              * getRotationMatrixXZ((uint8_t)yw);
                for (int row = 0; row < 4; row++)
                    for (int col = 0; col < 4; col++) {
                        int e = abs(fast.mat[row][col] - full.mat[row][col]);
                        worst_match = e > worst_match ? e : worst_match;
                    }
            }
    printf("rotations: by hand vs XY * YZ * XZ, worst difference %d of %d\n", worst_match, (int)ONE);
    check(worst_match <= 3, "rotationFromAngles == XY(roll) * YZ(pitch) * XZ(yaw)");

    Transform t;
    t.setRotation(rotationFromAngles(64, 0, 0));
    check(t.forward.x > 16000 && abs(t.forward.z) < 100, "yaw 64 (90 deg) faces +x, to the right");
    t.setRotation(rotationFromAngles(0, 64, 0));
    check(t.forward.y > 16000, "pitch 64 (90 deg) faces +y, up");

    // pointToRelativeSpace undoes pointToWorldSpace (the demo's derivation)
    t.setRotation(rotationFromAngles(37, 201, 90));
    t.position = Vector3(1000, -2000, 3000);
    Vector3 p(123, -456, 789);
    Vector3 back = t.pointToRelativeSpace(t.pointToWorldSpace(p));
    check(abs(back.x - p.x) <= 2 && abs(back.y - p.y) <= 2 && abs(back.z - p.z) <= 2,
          "pointToRelativeSpace(pointToWorldSpace(p)) == p");
}

static void test_packets()
{
    // a frame of objects comes back exactly
    Transform look;
    look.setRotation(rotationFromAngles(10, 20, 30));
    send(MESH_CAMERA, look.forward.x, look.forward.y, look.forward.z, 0, 0, 0);
    send(MESH_CAMERA_UP, look.up.x, look.up.y, look.up.z, 0, 0, 0);
    send(MESH_PLAYER, 100, -200, 300, 1, 2, 3);
    send(MESH_ENEMY, POS_MIN, POS_MAX, -1, 255, 128, 0);
    send(MESH_BOLT, 0, 0, 0, 0, 0, 0);
    check(!parseFromArduino(), "no frame before END_FRAME");
    send_end();
    check(parseFromArduino(), "frame arrives on END_FRAME");
    check(meshCount == 3, "3 meshes in the frame");
    check(meshes[0].data == &MESH_DATA[MESH_PLAYER] && meshes[1].data == &MESH_DATA[MESH_ENEMY] &&
          meshes[2].data == &MESH_DATA[MESH_BOLT], "mesh ids map to the right models");
    check(same(meshes[0].transform.position, Vector3(100 * 8, -200 * 8, 300 * 8)),
          "position 1/32 units -> 1/256 units");
    check(same(meshes[1].transform.position, Vector3(POS_MIN * 8, POS_MAX * 8, -8)),
          "extreme positions survive");
    Transform expect;
    expect.setRotation(rotationFromAngles(1, 2, 3));
    check(same(meshes[0].transform.forward, expect.forward) && same(meshes[0].transform.up, expect.up),
          "angles -> the same rotation");
    expect.setRotation(rotationFromAngles(10, 20, 30));
    check(same(camera.transform.forward, expect.forward) && same(camera.transform.up, expect.up),
          "camera packets turn the camera");
    check(abs(camera.transform.right.x - expect.right.x) <= 4 && abs(camera.transform.right.y - expect.right.y) <= 4 &&
          abs(camera.transform.right.z - expect.right.z) <= 4, "camera right = up x forward");

    // garbage, then half a packet, then a good frame
    uint8_t junk[100];
    for (int i = 0; i < 100; i++) junk[i] = (uint8_t)(rnd() & 0x7F);
    host_ard_push(junk, 100);
    uint8_t buf[PKT_BYTES];
    make_packet(buf, MESH_PLAYER, 1, 2, 3, 4, 5, 6);
    host_ard_push(buf, 5);                                      // cut off
    send(MESH_BOLT, 7, 8, 9, 0, 0, 0);
    send_end();
    check(parseFromArduino() && meshCount == 1 && meshes[0].data == &MESH_DATA[MESH_BOLT] &&
          same(meshes[0].transform.position, Vector3(56, 64, 72)),
          "recovers after garbage and a cut-off packet");
    check(same(camera.transform.forward, expect.forward), "camera carries over to the next frame");

    // too many objects: the extra ones are dropped, not written past the array
    for (int i = 0; i < MAX_MESHES + 6; i++) send(MESH_ENEMY, i, 0, 100, 0, 0, 0);
    send_end();
    check(parseFromArduino() && meshCount == MAX_MESHES, "frame capped at MAX_MESHES");

    // positions past the range are clamped by the writer, not wrapped around
    send(MESH_ENEMY, 99999, -99999, 40000, 0, 0, 0);
    send_end();
    check(parseFromArduino() && same(meshes[0].transform.position, Vector3(POS_MAX * 8, POS_MIN * 8, POS_MAX * 8)),
          "out-of-range positions are clamped");
}

static void shot(const char* dir, const char* name)
{
    host_words = 0;
    renderFrame();
    char path[512];
    snprintf(path, sizeof path, "%s/%s.png", dir, name);
    host_save_png(path);
    printf("  %-14s meshes %2d  triangles drawn %4d  GPU words %5ld  lit px %5d\n",
           name, meshCount, capturedCount, host_words, lit_pixels());
}

static void one_mesh(uint8_t id, int32_t x, int32_t y, int32_t z, uint8_t yw, uint8_t p, uint8_t r)
{
    camera = Camera();
    meshes[0].data = &MESH_DATA[id];
    meshes[0].transform = Transform();
    meshes[0].transform.position = Vector3(x, y, z);
    meshes[0].transform.setRotation(rotationFromAngles(yw, p, r));
    meshCount = 1;
}

static void test_drawing(const char* dir)
{
    printf("drawing (screenshots in %s):\n", dir);
    const uint8_t angles[] = { 0, 30, 64, 100, 160 };
    for (uint8_t a : angles) {
        char name[32];
        snprintf(name, sizeof name, "demo_%03u", a);
        demoScene(a);
        shot(dir, name);
        check(capturedCount > 50 && lit_pixels() > 2000, "demo ship draws");
    }

    one_mesh(MESH_PLAYER, 0, 0, -5 * UNIT, 0, 0, 0);
    shot(dir, "behind_camera");
    check(capturedCount == 0 && lit_pixels() == 0, "mesh behind the camera is skipped");

    one_mesh(MESH_PLAYER, 60 * UNIT, 0, 5 * UNIT, 0, 0, 0);
    shot(dir, "off_side");
    check(capturedCount == 0, "mesh far off the side is skipped");

    // turn the camera 45 degrees right: a mesh 45 degrees to the right is centred
    one_mesh(MESH_ENEMY, 8 * UNIT, 0, 8 * UNIT, 0, 0, 0);
    camera.transform.setRotation(rotationFromAngles(32, 0, 0));
    shot(dir, "camera_yaw");
    long sumx = 0, n = 0;
    for (int y = 0; y < 240; y++)
        for (int x = 0; x < 320; x++)
            if (host_fb[y][x]) { sumx += x; n++; }
    check(n > 300 && labs(sumx / (n ? n : 1) - 160) < 10, "camera yaw centres the mesh it turned to");

    one_mesh(MESH_PLAYER, 0, 0, UNIT, 0, 0, 0);
    shot(dir, "too_close");
    check(capturedCount > 0, "mesh through the near plane still draws its front part");

    // a full wave of invaders + the player
    camera = Camera();
    meshCount = 0;
    for (int r = 0; r < 5; r++)
        for (int c = 0; c < 11; c++) {
            Mesh& m = meshes[meshCount++];
            m.data = &MESH_DATA[MESH_ENEMY];
            m.transform = Transform();
            m.transform.position = Vector3((c - 5) * 2 * UNIT, (r - 1) * 2 * UNIT, 22 * UNIT);
            m.transform.setRotation(rotationFromAngles((uint8_t)(128 + c * 3), 0, 0));
        }
    Mesh& player = meshes[meshCount++];
    player.data = &MESH_DATA[MESH_PLAYER];
    player.transform = Transform();
    player.transform.position = Vector3(0, -5 * UNIT, 8 * UNIT);
    player.transform.setRotation(rotationFromAngles(128, 16, 0));
    shot(dir, "invader_wave");
    check(capturedCount > 600, "full wave draws");

    // the Arduino path draws the same picture as setting the scene directly
    demoScene(42);
    renderFrame();
    static uint16_t direct[240][320];
    memcpy(direct, host_fb, sizeof direct);
    send(MESH_CAMERA, 0, 0, CAMERA_ONE, 0, 0, 0);
    send(MESH_CAMERA_UP, 0, CAMERA_ONE, 0, 0, 0, 0);
    send(MESH_PLAYER, 0, 0, 9 * POS_SCALAR / 2, 42, 0, 0);
    send_end();
    check(parseFromArduino(), "demo frame through packets");
    renderFrame();
    check(memcmp(direct, host_fb, sizeof direct) == 0, "via packets == direct (same pixels)");
}

static void test_fuzz()
{
    int most = 0;
    for (int n = 0; n < 3000; n++) {
        camera = Camera();
        camera.transform.setRotation(rotationFromAngles((uint8_t)rnd(), (uint8_t)rnd(), (uint8_t)rnd()));
        meshCount = (int)(rnd() % (MAX_MESHES + 1));
        for (int i = 0; i < meshCount; i++) {
            Mesh& m = meshes[i];
            m.data = &MESH_DATA[rnd() % MESH_COUNT];
            m.transform = Transform();
            int32_t range = (n % 3 == 0) ? 65536 : 1024;          // anywhere, or close up
            int32_t x = (int32_t)(rnd() % range) - range / 2;
            int32_t y = (int32_t)(rnd() % range) - range / 2;
            int32_t z = (int32_t)(rnd() % range) - range / 2;
            if (n % 3 == 0 && (rnd() & 1)) x = (rnd() & 1) ? POS_MAX : POS_MIN;
            m.transform.position = Vector3(x * 8, y * 8, z * 8);     // as from a packet
            m.transform.setRotation(rotationFromAngles((uint8_t)rnd(), (uint8_t)rnd(), (uint8_t)rnd()));
        }
        renderFrame();
        if (capturedCount > most) most = capturedCount;
    }
    printf("fuzz: 3000 random scenes ok, most triangles in one frame %d\n", most);
}

int main(int argc, char** argv)
{
    const char* dir = argc > 1 ? argv[1] : ".";
    test_rotations();
    test_packets();
    test_drawing(dir);
    test_fuzz();
    if (failures) { printf("%d FAILED\n", failures); return 1; }
    printf("ALL PASSED\n");
    return 0;
}
