// main.cpp -- the Space Invaders 3D renderer on the FPGA CPU.
//
//
//   float -> int32_t      The CPU has no floating point. Two scales are used:
//                           points (positions, vertices):         UNIT = 256   means 1.0
//                           directions (right/up/forward, normals,
//                           sin/cos, rotation matrices):           ONE  = 16384 means 1.0
//                         Multiplying by a direction and then ">> 14" divides the
//                         16384 back out, so the result keeps the other number's scale.
//   w                     kept, like the demo: points have w = UNIT (1.0), matrices
//                         are 4x4, and the projection matrix puts the depth in w.
//   parseFromFile         -> the .obj files become arrays at build time (mesh_data.h)
//   step() / glfwGetKey   -> parseFromArduino(): packets from the Arduino (protocol.h)
//   fillTriangle/drawLine -> the GPU's triangle and line commands
#include <stdint.h>
#ifdef HOST_TEST
#include "host/host_gpu.h"     // PC test build: draws into an image instead of the GPU
#else
#include "gpu.h"
#endif
#include "protocol.h"
#include "mesh_data.h"

const int WIDTH = 320;
const int HEIGHT = 240;

const int32_t ONE = 16384;     // 1.0 for directions
const int32_t UNIT = 256;      // 1.0 for points

// sin(i * 360 / 256 degrees) * ONE. Angles are 0..255 for a full turn (protocol.h).
static const int16_t SIN_TABLE[256] = {
         0,    402,    804,   1205,   1606,   2006,   2404,   2801,
      3196,   3590,   3981,   4370,   4756,   5139,   5520,   5897,
      6270,   6639,   7005,   7366,   7723,   8076,   8423,   8765,
      9102,   9434,   9760,  10080,  10394,  10702,  11003,  11297,
     11585,  11866,  12140,  12406,  12665,  12916,  13160,  13395,
     13623,  13842,  14053,  14256,  14449,  14635,  14811,  14978,
     15137,  15286,  15426,  15557,  15679,  15791,  15893,  15986,
     16069,  16143,  16207,  16261,  16305,  16340,  16364,  16379,
     16384,  16379,  16364,  16340,  16305,  16261,  16207,  16143,
     16069,  15986,  15893,  15791,  15679,  15557,  15426,  15286,
     15137,  14978,  14811,  14635,  14449,  14256,  14053,  13842,
     13623,  13395,  13160,  12916,  12665,  12406,  12140,  11866,
     11585,  11297,  11003,  10702,  10394,  10080,   9760,   9434,
      9102,   8765,   8423,   8076,   7723,   7366,   7005,   6639,
      6270,   5897,   5520,   5139,   4756,   4370,   3981,   3590,
      3196,   2801,   2404,   2006,   1606,   1205,    804,    402,
         0,   -402,   -804,  -1205,  -1606,  -2006,  -2404,  -2801,
     -3196,  -3590,  -3981,  -4370,  -4756,  -5139,  -5520,  -5897,
     -6270,  -6639,  -7005,  -7366,  -7723,  -8076,  -8423,  -8765,
     -9102,  -9434,  -9760, -10080, -10394, -10702, -11003, -11297,
    -11585, -11866, -12140, -12406, -12665, -12916, -13160, -13395,
    -13623, -13842, -14053, -14256, -14449, -14635, -14811, -14978,
    -15137, -15286, -15426, -15557, -15679, -15791, -15893, -15986,
    -16069, -16143, -16207, -16261, -16305, -16340, -16364, -16379,
    -16384, -16379, -16364, -16340, -16305, -16261, -16207, -16143,
    -16069, -15986, -15893, -15791, -15679, -15557, -15426, -15286,
    -15137, -14978, -14811, -14635, -14449, -14256, -14053, -13842,
    -13623, -13395, -13160, -12916, -12665, -12406, -12140, -11866,
    -11585, -11297, -11003, -10702, -10394, -10080,  -9760,  -9434,
     -9102,  -8765,  -8423,  -8076,  -7723,  -7366,  -7005,  -6639,
     -6270,  -5897,  -5520,  -5139,  -4756,  -4370,  -3981,  -3590,
     -3196,  -2801,  -2404,  -2006,  -1606,  -1205,   -804,   -402
};

int32_t isin(uint8_t angle) { return SIN_TABLE[angle]; }
int32_t icos(uint8_t angle) { return SIN_TABLE[(uint8_t)(angle + 64)]; } // a quarter turn later

struct Matrix;

struct Vector3 {
    int32_t x, y, z, w;

    // w = is homogeneous coordinate used for translations within matrix transformations
    Vector3(int32_t x = 0, int32_t y = 0, int32_t z = 0, int32_t w = UNIT) : x(x), y(y), z(z), w(w) {

    }

    // One of the two must be a direction (ONE = 1.0); the answer is in the other's scale.
    // 64-bit inside because a far-away point times 16384 doesn't fit in 32 bits.
    int32_t dot(const Vector3& other) const {
        return (int32_t)(((int64_t)x * other.x + (int64_t)y * other.y + (int64_t)z * other.z) >> 14);
    }

    Vector3 cross(const Vector3& other) const {
        return Vector3(
            (int32_t)(((int64_t)y * other.z - (int64_t)z * other.y) >> 14),
            (int32_t)(((int64_t)z * other.x - (int64_t)x * other.z) >> 14),
            (int32_t)(((int64_t)x * other.y - (int64_t)y * other.x) >> 14)
        );
    }

    Vector3 operator+(const Vector3& other) const {
        return Vector3(x + other.x, y + other.y, z + other.z);
    }

    Vector3 operator-(const Vector3& other) const {
        return Vector3(x - other.x, y - other.y, z - other.z);
    }

    Vector3 operator*(int32_t scalar) const {
        return Vector3(
            (int32_t)(((int64_t)x * scalar) >> 14),
            (int32_t)(((int64_t)y * scalar) >> 14),
            (int32_t)(((int64_t)z * scalar) >> 14)
        );
    }

    Vector3 operator*(const Matrix& other) const;

    Vector3& operator+=(const Vector3& other) {
        *this = *this + other;
        return *this;
    }

    Vector3& operator-=(const Vector3& other) {
        *this = *this - other;
        return *this;
    }
};


struct Triangle {
    Vector3 vertices[3];
    Vector3 normal; 
    uint16_t color;            // RGB565
    uint16_t outline;          // colour of the lines around it
    int32_t depth;            // getAvgZ(), worked out once when the triangle is stored (for the sort)

    Vector3 getSurfaceNormal() const {
        return normal;
    }

    // The demo divided by 3. Skipped: it doesn't change which triangle is further away.
    int32_t getAvgZ() const {
        return vertices[0].z + vertices[1].z + vertices[2].z;
    }
};


// The demo's 4x4 matrix. Every number in it uses ONE = 1.0, so
// "vector * matrix" keeps the vector's scale. Row 3 is the position: a point's
// w (UNIT) times a row-3 number n gives UNIT * n / ONE, the position in UNITs.
struct Matrix {
    int32_t mat[4][4] = {};

    Matrix operator*(const Matrix& other) const {
        Matrix result;

        for (int row = 0; row < 4; row++) {
            for (int col = 0; col < 4; col++) {
                int64_t sum = (int64_t)mat[row][0] * other.mat[0][col]
                            + (int64_t)mat[row][1] * other.mat[1][col]
                            + (int64_t)mat[row][2] * other.mat[2][col]
                            + (int64_t)mat[row][3] * other.mat[3][col];
                result.mat[row][col] = (int32_t)(sum >> 14);
            }
        }

        return result;
    }
};

// vector * matrix, like the demo (64-bit inside: positions can be big)
Vector3 Vector3::operator*(const Matrix& other) const {
    return Vector3(
        (int32_t)(((int64_t)x * other.mat[0][0] + (int64_t)y * other.mat[1][0] + (int64_t)z * other.mat[2][0] + (int64_t)w * other.mat[3][0]) >> 14),
        (int32_t)(((int64_t)x * other.mat[0][1] + (int64_t)y * other.mat[1][1] + (int64_t)z * other.mat[2][1] + (int64_t)w * other.mat[3][1]) >> 14),
        (int32_t)(((int64_t)x * other.mat[0][2] + (int64_t)y * other.mat[1][2] + (int64_t)z * other.mat[2][2] + (int64_t)w * other.mat[3][2]) >> 14),
        (int32_t)(((int64_t)x * other.mat[0][3] + (int64_t)y * other.mat[1][3] + (int64_t)z * other.mat[2][3] + (int64_t)w * other.mat[3][3]) >> 14)
    );
}

// Fast versions of "vector * matrix" for model data only (the vertices and
// normals in mesh_data.h). Those are int16_t, so at most 32,767, and rotation
// numbers are at most ONE (16,384): 3 x 32,767 x 16,384 = 1.6 billion, which
// always fits in 32 bits. World positions can be far bigger, so anything that
// touches them keeps the 64-bit maths above.
// Model points have w = UNIT, and UNIT * n / ONE is n / 64: that's the position row.
Vector3 modelPointTimes(const MeshVert& v, const Matrix& m) {
    return Vector3(
        ((v.x * m.mat[0][0] + v.y * m.mat[1][0] + v.z * m.mat[2][0]) >> 14) + (m.mat[3][0] >> 6),
        ((v.x * m.mat[0][1] + v.y * m.mat[1][1] + v.z * m.mat[2][1]) >> 14) + (m.mat[3][1] >> 6),
        ((v.x * m.mat[0][2] + v.y * m.mat[1][2] + v.z * m.mat[2][2]) >> 14) + (m.mat[3][2] >> 6)
    );
}

// a direction only turns: the position row is left out
Vector3 modelNormalTimes(const MeshTri& t, const Matrix& m) {
    return Vector3(
        (t.nx * m.mat[0][0] + t.ny * m.mat[1][0] + t.nz * m.mat[2][0]) >> 14,
        (t.nx * m.mat[0][1] + t.ny * m.mat[1][1] + t.nz * m.mat[2][1]) >> 14,
        (t.nx * m.mat[0][2] + t.ny * m.mat[1][2] + t.nz * m.mat[2][2]) >> 14
    );
}

struct Transform {
    Vector3 position; // UNIT = 1.0

    Vector3 right = Vector3(ONE, 0, 0); // ONE = 1.0
    Vector3 up = Vector3(0, ONE, 0);
    Vector3 forward = Vector3(0, 0, ONE);

    // The rows of a rotation matrix are where right/up/forward end up.
    void setRotation(const Matrix& rotation) {
        right = Vector3(rotation.mat[0][0], rotation.mat[0][1], rotation.mat[0][2]);
        up = Vector3(rotation.mat[1][0], rotation.mat[1][1], rotation.mat[1][2]);
        forward = Vector3(rotation.mat[2][0], rotation.mat[2][1], rotation.mat[2][2]);
    }

    // the matrix pointToWorldSpace uses
    // (matrix numbers use ONE = 1.0, so the position is turned from UNITs into ONEs)
    Matrix worldMatrix() const {
        Matrix matrix{
            {
                {right.x, right.y, right.z, 0},
                {up.x, up.y, up.z, 0},
                {forward.x, forward.y, forward.z, 0},
                {position.x * (ONE / UNIT), position.y * (ONE / UNIT), position.z * (ONE / UNIT), ONE},
            }
        };

        return matrix;
    }

    // the matrix pointToRelativeSpace uses
    Matrix relativeMatrix() const {
        /*

        Derivation for this inverse
        Q = Ax + By + Cz + T
        Q - T = Ax + By + Cz


        (Q - T) . A = (A . A)x + (A . B)y + (A . C)z
        (Q - T) . A = 1x + 0y + 0z (remember directions are orthogonal so everything except x cancels)

        (Q - T) . B = y
        (C - T) . C = z


        (Q - T)x * Ax + (Q - T)y * Ay + (Q - T)z * Az + (Q - T) = x
        Qx * Ax + Qy * Ay + Qz * Az + -T . A

        */

        Matrix matrix{
            {
                {right.x, up.x, forward.x, 0},
                {right.y, up.y, forward.y, 0},
                {right.z, up.z, forward.z, 0},
                {-position.dot(right) * (ONE / UNIT), -position.dot(up) * (ONE / UNIT), -position.dot(forward) * (ONE / UNIT), ONE},
            }
        };

        return matrix;
    }

    // takes relative vectors in transform's orthnormal basis and translates to world space
    Vector3 pointToWorldSpace(const Vector3& v) const {
        return v * worldMatrix();
    }

    // takes world point and translates into local coordinate system of the Transform
    Vector3 pointToRelativeSpace(const Vector3& v) const {
        return v * relativeMatrix();
    }

    // takes world vector and translates into local coordinate system of the Transform
    Vector3 vectorToRelativeSpace(const Vector3& v) const {
        return Vector3(v.dot(right), v.dot(up), v.dot(forward));
    }

    // takes relative vector in transform's orthnormal basis and translates to world space
    Vector3 vectorToWorldSpace(const Vector3& v) const {
        return right * v.x + up * v.y + forward * v.z;
    }
};


Matrix identityMatrix() {
    Matrix matrix;

    for (int i = 0; i < 4; i++) {
        matrix.mat[i][i] = ONE;
    }

    return matrix;
}

const int32_t NEAR_PLANE = UNIT / 10;     // .1
const int32_t FAR_PLANE = 1000 * UNIT;    // 1000

// The demo's projectionMatrix. fov is in degrees, aspectRatio uses ONE = 1.0,
// nearPlane / farPlane use UNIT = 1.0. All the numbers in the matrix use ONE.
Matrix projectionMatrix(int32_t aspectRatio, int32_t fov = 90, int32_t nearPlane = NEAR_PLANE, int32_t farPlane = FAR_PLANE) {

    // 1 / tan(fov / 2) = cos(fov / 2) / sin(fov / 2)
    // half the fov in the sine table's steps (256 steps = 360 degrees), rounded
    uint8_t halfFov = (uint8_t)((fov * 128 + 180) / 360);
    int32_t fovScalar = icos(halfFov) * ONE / isin(halfFov);

    // far / (far - near), written as 1 + near / (far - near) so it fits in 32 bits
    int32_t zScalar = ONE + nearPlane * ONE / (farPlane - nearPlane);

    // the near plane in ONEs instead of UNITs (it sits on the position row)
    int32_t near = nearPlane * (ONE / UNIT);

    Matrix matrix{
        {
            {fovScalar, 0, 0, 0},
            {0, (fovScalar * aspectRatio) >> 14, 0, 0},
            {0, 0, zScalar, ONE},
            {0, 0, -((near * zScalar) >> 14), 0},
        }
    };

    return matrix;
}

int32_t clampToScreenRange(int32_t v) {
    return v < -32000 ? -32000 : (v > 32000 ? 32000 : v);
}

// The demo's "projected / projected.w" then the viewport transformation
//   screen x = (x / w + 1) / 2 * WIDTH          screen y = HEIGHT - (y / w + 1) / 2 * HEIGHT
// rearranged so the divide comes last (with integers, x / w on its own would
// round to -1, 0 or 1). z keeps the depth (w) for sorting.
Vector3 toScreen(const Vector3& projected) {
    int32_t x = WIDTH / 2 + projected.x * (WIDTH / 2) / projected.w;
    int32_t y = HEIGHT / 2 - projected.y * (HEIGHT / 2) / projected.w;

    return Vector3(clampToScreenRange(x), clampToScreenRange(y), projected.w);
}

struct Camera {
    Transform transform;
    int32_t fov = 70; // degrees
};

struct Mesh {
    const MeshData* data = nullptr; // the model's vertices and triangles (mesh_data.h)
    Transform transform;
};

Matrix getRotationMatrixXY(uint8_t theta) {
    int32_t c = icos(theta), s = isin(theta);
    Matrix result{
        {
            {c, -s, 0, 0},
            {s, c, 0, 0},
            {0, 0, ONE, 0},
            {0, 0, 0, ONE}
        }
    };

    return result;
}

Matrix getRotationMatrixXZ(uint8_t theta) {
    int32_t c = icos(theta), s = isin(theta);
    Matrix result{
        {
            {c, 0, -s, 0},
            {0, ONE, 0, 0},
            {s, 0, c, 0},
            {0, 0, 0, ONE}
        }
    };

    return result;
}

Matrix getRotationMatrixYZ(uint8_t theta) {
    int32_t c = icos(theta), s = isin(theta);
    Matrix result{
        {
            {ONE, 0, 0, 0},
            {0, c, -s, 0},
            {0, s, c, 0},
            {0, 0, 0, ONE}
        }
    };

    return result;
}

// yaw turns (XZ), pitch looks up/down (YZ), roll tilts (XY)
// Euler angles in ZXY order
//   forward = (sin yaw cos pitch, sin pitch, cos yaw cos pitch)
// so the Arduino turns its basis vectors into angles with
//   pitch = asin(forward.y), yaw = atan2(forward.x, forward.z),
//   roll  = atan2(up . right0, up . up0), where right0 / up0 are right / up
//           for the same yaw and pitch with roll 0.
Matrix rotationFromAngles(uint8_t yaw, uint8_t pitch, uint8_t roll) {
    // return getRotationMatrixXY(roll) * getRotationMatrixYZ(pitch) * getRotationMatrixXZ(yaw);
    //
    // The line above is the whole idea, but it's two full matrix multiplies (128
    // multiply-adds, mostly by 0 and 1) for every object in every frame.
    // Below is the same product multiplied out by hand: 16 multiplies.
    int32_t cosYaw = icos(yaw), sinYaw = isin(yaw);
    int32_t cosPitch = icos(pitch), sinPitch = isin(pitch);
    int32_t cosRoll = icos(roll), sinRoll = isin(roll);

    // YZ(pitch) * XZ(yaw): right / up / forward after turning and looking up, not tilted yet
    Vector3 right(cosYaw, 0, -sinYaw);
    Vector3 up(-(sinPitch * sinYaw >> 14), cosPitch, -(sinPitch * cosYaw >> 14));
    Vector3 forward(cosPitch * sinYaw >> 14, sinPitch, cosPitch * cosYaw >> 14);

    // XY(roll) * that: the tilt leans right and up into each other, forward stays put
    Vector3 tiltedRight = right * cosRoll - up * sinRoll;
    Vector3 tiltedUp = right * sinRoll + up * cosRoll;

    Matrix result{
        {
            {tiltedRight.x, tiltedRight.y, tiltedRight.z, 0},
            {tiltedUp.x, tiltedUp.y, tiltedUp.z, 0},
            {forward.x, forward.y, forward.z, 0},
            {0, 0, 0, ONE}
        }
    };

    return result;
}

// ---- drawing ---------------------------------------------------------------

void fillTriangle(const Triangle& t) {
    gpu_triangle(t.vertices[0].x, t.vertices[0].y,
                 t.vertices[1].x, t.vertices[1].y,
                 t.vertices[2].x, t.vertices[2].y, t.color);
}

void drawTriangle(const Triangle& t, uint16_t color) {
    for (int i = 0; i < 3; i++) {
        const Vector3& start = t.vertices[i];
        const Vector3& end = t.vertices[(i + 1) % 3];
        gpu_line(start.x, start.y, end.x, end.y, color);
    }
}

// RGB565 colour scaled by brightness 0..256
uint16_t shade(uint16_t color, int32_t brightness) {
    int32_t r = ((color >> 11) & 31) * brightness >> 8;
    int32_t g = ((color >> 5) & 63) * brightness >> 8;
    int32_t b = (color & 31) * brightness >> 8;
    return (uint16_t)((r << 11) | (g << 5) | b);
}


const Vector3 LIGHT_DIRECTION = Vector3(5461, -10923, 10923); // travelling right, down, forward
const int32_t AMBIENT = 90; // brightness of faces that are in shadow
const int32_t OUTLINE_BRIGHTNESS = 110; // outline = the face's colour at 110/256 brightness

// ---- the scene ---------------------------------------------------------------

const int MAX_MESHES = 160; // objects per frame (the game sends about 80 at most)
const int32_t BACKGROUND_DEPTH = 0x7FFFFFFF; // the depth given to a background model's triangles (see MeshData.background)
const int MAX_CAPTURED = 2048; // triangles per frame
const int MAX_MESH_VERTS = 1024; // vertices per model

Camera camera;
Mesh meshes[MAX_MESHES];
int meshCount = 0;

// All captured triangles in the scene
Triangle captured[MAX_CAPTURED];
int capturedCount = 0;

Triangle* drawOrder[MAX_CAPTURED];

// one mesh's vertices: in the camera's space, and projected onto the screen
Vector3 relativeVertices[MAX_MESH_VERTS];
Vector3 screenVertices[MAX_MESH_VERTS];

// Packets (protocol.h) build up the next frame in `incoming`. When END_FRAME
// arrives it becomes the scene that gets drawn. So the Arduino and the FPGA
// never wait for each other: the last complete frame is always what's drawn.

Mesh incoming[MAX_MESHES];
int incomingCount = 0;
Transform incomingCamera;

uint8_t packet[PKT_BYTES];
int packetLength = -1; //-1 = waiting for a flag bit

// Reads the packet's fields back in the order the Arduino wrote them,
// skipping each byte's first bit (flag bit)
struct PacketReader {
    const uint8_t* bytes;
    int index = 0;
    int bitsLeft = 0;
    uint8_t current = 0;

    // Reads the next `width` bits as one number. It takes as many bits as the
    // current byte still has, then moves on to the next byte for the rest.
    uint32_t read(int width) {
        uint32_t value = 0;
        while (width > 0) {
            if (bitsLeft == 0) {
                current = bytes[index++] & PKT_DATA_MASK;
                bitsLeft = PKT_BITS_PER_BYTE;
            }
            int take = width < bitsLeft ? width : bitsLeft;
            bitsLeft -= take;
            width -= take;
            value = (value << take) | ((current >> bitsLeft) & ((1u << take) - 1));
        }
        return value;
    }

    int32_t readSigned(int width) {          // two's complement -> negative numbers
        uint32_t value = read(width);
        if (value & (1u << (width - 1))) {
            value |= ~0u << width;
        }
        return (int32_t)value;
    }
};

// Turns one whole packet into a mesh (or the camera, or the end of a frame).
// Returns true when a frame is complete.
bool parsePacket() {
    PacketReader reader;
    reader.bytes = packet;

    uint8_t meshId = (uint8_t)reader.read(BITS_MESH);

    int32_t x = reader.readSigned(BITS_POS);
    int32_t y = reader.readSigned(BITS_POS);
    int32_t z = reader.readSigned(BITS_POS);

    uint8_t yaw = (uint8_t)reader.read(BITS_ANGLE);
    uint8_t pitch = (uint8_t)reader.read(BITS_ANGLE);
    uint8_t roll = (uint8_t)reader.read(BITS_ANGLE);

    if (meshId == MESH_END_FRAME) {
        for (int i = 0; i < incomingCount; i++) {
            meshes[i] = incoming[i];
        }
        meshCount = incomingCount;
        camera.transform = incomingCamera;
        incomingCount = 0; // camera carries over to the next frame
        return true;
    }

    // The camera arrives as two directions (forward, then up) instead of angles:
    // x, y, z are the direction itself, with CAMERA_ONE = ONE = 1.0.
    // right isn't sent: it's whatever is perpendicular to the other two.
    if (meshId == MESH_CAMERA) {
        incomingCamera.forward = Vector3(x, y, z);
    } else if (meshId == MESH_CAMERA_UP) {
        incomingCamera.up = Vector3(x, y, z);
        incomingCamera.right = incomingCamera.up.cross(incomingCamera.forward);
    } else if (meshId < MESH_COUNT && incomingCount < MAX_MESHES) {
        Mesh& mesh = incoming[incomingCount++];
        mesh.data = &MESH_DATA[meshId];
        mesh.transform.position = Vector3(x * (UNIT / POS_SCALAR),
                                          y * (UNIT / POS_SCALAR),
                                          z * (UNIT / POS_SCALAR));
        mesh.transform.setRotation(rotationFromAngles(yaw, pitch, roll));
    }
    return false;
}

// Reads every byte the Arduino has sent so far (never waits for more) and
// collects them into packets
// returns true if a whole new frame arrived.
bool parseFromArduino() {
    bool newFrame = false;

    int received = ard_getc(); // -1 when the queue is empty
    while (received >= 0) {
        uint8_t byte = (uint8_t)received;

        // start
        if (byte & PKT_START_BIT) {
            packet[0] = byte;
            packetLength = 1;
        }
        // the rest of the packet
        else if (packetLength > 0) { 
            packet[packetLength++] = byte;
            if (packetLength == PKT_BYTES) {
                newFrame |= parsePacket();
                packetLength = -1;
            }
        } // else, junk before the first flag bit

        received = ard_getc();
    }

    return newFrame;
}

// ---- rendering: the body of the demo's while loop ----------------------------

// cameraMatrix = camera.transform.relativeMatrix(), worked out once per frame
void renderMesh(const Mesh& mesh, const Matrix& cameraMatrix, const Matrix& projMatrix) {
    const MeshData& data = *mesh.data;
    if (data.numVerts > MAX_MESH_VERTS) {
        return;
    }

    // Skip the whole mesh if it's behind the camera or off the side of the screen.
    // (= camera.transform.pointToRelativeSpace(mesh.transform.position))
    Vector3 center = mesh.transform.position * cameraMatrix;
    int32_t r = data.radius;
    if (center.z + r < NEAR_PLANE) {
        return;
    }

    // how many pixels 1 unit sideways moves at depth 1 (from the projection matrix)
    int32_t pixelsX = (WIDTH / 2) * projMatrix.mat[0][0] >> 14;
    int32_t pixelsY = (HEIGHT / 2) * projMatrix.mat[1][1] >> 14;
    int32_t ax = center.x < 0 ? -center.x : center.x;
    int32_t ay = center.y < 0 ? -center.y : center.y;
    if ((ax - r) * pixelsX > (center.z + r) * (WIDTH / 2) ||
        (ay - r) * pixelsY > (center.z + r) * (HEIGHT / 2)) {
        return;
    }

    // translate from object space to world space then find it in camera's local axis
    // Matrix toCamera = mesh.transform.worldMatrix() * cameraMatrix;
    //
    // The full multiply above is 64 multiply-adds. Its answer, row by row, is just
    // the mesh as the camera sees it:
    //   rows 0-2: the mesh's right / up / forward, in the camera's space
    //   row 3:    the mesh's position in the camera's space = center, from above
    // so each row is worked out directly instead. Same matrix, 27 multiply-adds.
    Vector3 right = camera.transform.vectorToRelativeSpace(mesh.transform.right);
    Vector3 up = camera.transform.vectorToRelativeSpace(mesh.transform.up);
    Vector3 forward = camera.transform.vectorToRelativeSpace(mesh.transform.forward);
    Matrix toCamera{
        {
            {right.x, right.y, right.z, 0},
            {up.x, up.y, up.z, 0},
            {forward.x, forward.y, forward.z, 0},
            {center.x * (ONE / UNIT), center.y * (ONE / UNIT), center.z * (ONE / UNIT), ONE},
        }
    };

    // Calculate each vertex transform (store so you only do it once)
    // was happening ~6 times at most before (corner verticies)

    for (int i = 0; i < data.numVerts; i++) {
        relativeVertices[i] = modelPointTimes(data.verts[i], toCamera);

        // Projection
        if (relativeVertices[i].z >= NEAR_PLANE) {
            // Calculate projected vector (depth stored in the homogeneous coordinate w)
            // Vector3 projected = relativeVertices[i] * projMatrix;
            //
            // The full multiply above does 16 multiply-adds, but the projection
            // matrix is mostly zeros:
            //   { f,  0,  0,      0   }
            //   { 0,  fa, 0,      0   }
            //   { 0,  0,  zs,     ONE }
            //   { 0,  0,  -n*zs,  0   }
            // so it works out to x * f, y * fa and w = z * ONE / ONE = z.
            // (z is left out: toScreen doesn't use it.) Same answer, 2 multiplies.
            const Vector3& v = relativeVertices[i];
            Vector3 projected(
                (int32_t)(((int64_t)v.x * projMatrix.mat[0][0]) >> 14),
                (int32_t)(((int64_t)v.y * projMatrix.mat[1][1]) >> 14),
                0,
                v.z
            );

            screenVertices[i] = toScreen(projected);
        }
    }

    for (int i = 0; i < data.numTris; i++) {
        if (capturedCount >= MAX_CAPTURED) {
            continue;
        }

        const MeshTri& tri = data.tris[i];

        const Vector3& a = relativeVertices[tri.a];
        const Vector3& b = relativeVertices[tri.b];
        const Vector3& c = relativeVertices[tri.c];

        // Clip tris which have atleast one vertex behind the near plane
        if (a.z < NEAR_PLANE || b.z < NEAR_PLANE || c.z < NEAR_PLANE) {
            continue;
        }

        // the face normal, from the model into the camera's space
        // (= vectorToWorldSpace then vectorToRelativeSpace, in one go)
        Vector3 surfaceNormal = modelNormalTimes(tri, toCamera);

        

        //Vector3 camRay = (a - camera.transform.position);
        Vector3 camRay = a; // (a is already in camera space)

        // Cull unseen triangle faces that aren't facing toward camera
        if (camRay.dot(surfaceNormal) >= 0) {
            continue;
        }

        // can't immediately draw the projected triangle (we need to sort by depth)
        // so store new triangle, so we can use it later
        Triangle& newTri = captured[capturedCount++];
        newTri.vertices[0] = screenVertices[tri.a];
        newTri.vertices[1] = screenVertices[tri.b];
        newTri.vertices[2] = screenVertices[tri.c];
        newTri.normal = surfaceNormal;
        // the stars are the background: they count as further away than anything else can be
        newTri.depth = data.background ? BACKGROUND_DEPTH : newTri.getAvgZ();

        // Models that glow (stars, the sun, laser bolts, the crosshair) make their
        // own light: always the full colour, outline included
        if (data.glows) {
            newTri.color = tri.color;
            newTri.outline = tri.color;
            continue;
        }

        // Lighting (both are directions, at most ONE, so 32-bit is enough)
        int32_t lit = -(surfaceNormal.x * LIGHT_DIRECTION.x + surfaceNormal.y * LIGHT_DIRECTION.y
                        + surfaceNormal.z * LIGHT_DIRECTION.z) >> 14;
        if (lit < 0) {
            lit = 0;
        }
        newTri.color = shade(tri.color, AMBIENT + ((256 - AMBIENT) * lit >> 14));
        newTri.outline = shade(newTri.color, OUTLINE_BRIGHTNESS);
    }
}

// Sorts the triangles by depth, farthest first
// (triangles farther back get drawn first so closer ones draw over them)
//
// Radix sort, so nothing is compared: the triangles are dealt into 256 piles by
// one byte of their depth and picked back up pile by pile. Doing that for each
// of the depth's 4 bytes, lowest byte first, leaves them in order.
// (The merge sort this replaced moved every triangle about 17 times, this moves it 4.)
Triangle* sortTemp[MAX_CAPTURED];
int pileEnd[256];

// which pile a triangle belongs in for one byte of its depth (pile 0 = farthest)
int pileOf(const Triangle* triangle, int shift) {
    return 255 - ((triangle->depth >> shift) & 255);
}

// one deal: from -> to, in pile order
void sortPass(Triangle** from, Triangle** to, int count, int shift) {
    // count how many triangles go in each pile
    for (int pile = 0; pile < 256; pile++) {
        pileEnd[pile] = 0;
    }
    for (int i = 0; i < count; i++) {
        pileEnd[pileOf(from[i], shift)]++;
    }

    // turn the counts into where each pile ends in `to`
    for (int pile = 1; pile < 256; pile++) {
        pileEnd[pile] += pileEnd[pile - 1];
    }

    // fill each pile from its end, going backwards through `from`,
    // so triangles in the same pile stay in the order they were in
    for (int i = count - 1; i >= 0; i--) {
        to[--pileEnd[pileOf(from[i], shift)]] = from[i];
    }
}

void sortByDepth(Triangle** list, int count) {
    sortPass(list, sortTemp, count, 0);
    sortPass(sortTemp, list, count, 8);
    sortPass(list, sortTemp, count, 16);
    sortPass(sortTemp, list, count, 24);
}

void computeSceneProjection() {
    Matrix projMatrix = projectionMatrix(WIDTH * ONE / HEIGHT, camera.fov);
    Matrix cameraMatrix = camera.transform.relativeMatrix();
    for (int i = 0; i < meshCount; i++) {
        renderMesh(meshes[i], cameraMatrix, projMatrix);
    }

    // Apply depth buffering using painter's algorithm
    for (int i = 0; i < capturedCount; i++) {
        drawOrder[i] = &captured[i];
    }
    sortByDepth(drawOrder, capturedCount);
}

void renderFrame() {
    capturedCount = 0;

    computeSceneProjection();

    // Clear the screen to black
    gpu_clear(0x0000);

    // Rasterization
    for (int i = 0; i < capturedCount; i++) {
        const Triangle& capturedTri = *drawOrder[i];

        fillTriangle(capturedTri);
        // Wireframe
        if (false) {
            drawTriangle(capturedTri, capturedTri.outline);
        }
    }
}

#ifndef HOST_TEST
// the CPU's own serial port (USB to the PC), for debug text
const uint32_t UART_DATA_REG = 0x10000000u;
const uint32_t UART_STAT_REG = 0x10000004u;

void print(const char* s) {
    while (*s) {
        while (REG32(UART_STAT_REG) & 1u) { }
        REG8(UART_DATA_REG) = (uint8_t)*s++;
    }
}

extern "C" int main() {
    // wait until the GPU's memory and clocks are ready
    while ((gpu_sys() & (GPU_SYS_INIT | GPU_SYS_PLL)) != (GPU_SYS_INIT | GPU_SYS_PLL)) { }
    gpu_reg_write(GPU_REG_LAYER_CTRL, 0x01);
    gpu_bg_color(0x0000);
    gpu_wait_idle();

    print("\n=== space renderer ===\n");
    print("waiting for the Arduino on pin 73\n");

    const uint32_t ARDUINO_TIMEOUT = 180;   // frames with nothing from the Arduino -> disconnected
    uint32_t frame = 0;
    uint32_t lastArduinoFrame = 0;
    bool connected = false;

    while (true) {
        frame++;

        if (parseFromArduino()) {
            lastArduinoFrame = frame;
            if (!connected) {
                connected = true;
                print("arduino: connected\n");
            }
        } else if (connected && frame - lastArduinoFrame > ARDUINO_TIMEOUT) {
            connected = false;
            meshCount = 0;                   // empty scene: black screen until it's back
            print("arduino: lost, waiting\n");
        }

        // meshCount is 0 until the first frame arrives, so this draws a black screen
        renderFrame();

        // show it: wait for the screen to finish drawing the old frame, then swap
        gpu_wait_vblank();
        gpu_swap();
        gpu_wait_idle();

        // tell the Arduino "ready for the next frame" (pin 74; harmless if it isn't wired)
        ard_putc('R');
    }
}
#endif
