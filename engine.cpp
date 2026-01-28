//pulsar engine
//copyright (c) 2025 by kofe


#ifndef ENGINE_CPP
#define ENGINE_CPP

#include <SDL2/SDL.h>
#include <vector>
#include <cmath>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>

enum ColliderType { 
    COLLIDER_NONE = 0, 
    COLLIDER_BOX = 1, 
    COLLIDER_SPHERE = 2, 
    COLLIDER_CYLINDER = 3, 
    COLLIDER_MESH = 4 
};

struct Vec3 { 
    float x, y, z; 
    Vec3 operator-(const Vec3& v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec3 operator+(const Vec3& v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec3 operator*(float f) const { return {x * f, y * f, z * f}; }
    float dot(const Vec3& v) const { return x * v.x + y * v.y + z * v.z; }
    Vec3 cross(const Vec3& v) const { return {y * v.z - z * v.y, z * v.x - x * v.z, x * v.y - y * v.x}; }
    float lengthSq() const { return x * x + y * y + z * z; }
    float length() const { return sqrtf(x * x + y * y + z * z); }
    Vec3 normalize() { float l = length(); return (l > 0.00001f) ? (*this * (1.0f / l)) : Vec3{0, 0, 0}; }
};

struct Vertex { 
    Vec3 pos; 
    float u, v; 
    float nx, ny, nz;
};

struct Point2D { 
    float x, y, z; 
    float u, v; 
    float light; 
};

struct Collider {
    ColliderType type;
    Vec3 size;
    Vec3 offset;
    std::vector<Vec3> mesh_vertices;
};

struct TGAData {
    int w, h;
    std::vector<uint32_t> pixels;
};

class Core {
public:
    SDL_Window* window;
    SDL_Renderer* renderer;
    SDL_Texture* screenTexture;
    uint32_t* frameBuffer;
    float* zBuffer;
    int sw, sh;
    bool running;
    float deltaTime;
    uint32_t last_tick;

    Core(int width = 640, int height = 480) : sw(width), sh(height), running(true), deltaTime(0), last_tick(0) {
        SDL_Init(SDL_INIT_VIDEO);
        window = SDL_CreateWindow("PRO_ENGINE_3D", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1920, 1080, SDL_WINDOW_FULLSCREEN);
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
        screenTexture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, sw, sh);
        frameBuffer = new uint32_t[sw * sh];
        zBuffer = new float[sw * sh];
        last_tick = SDL_GetTicks();
    }

    TGAData loadTGA(const std::string& path) {
        TGAData data;
        std::ifstream file(path, std::ios::binary);
        if (!file.is_open()) return data;
        uint8_t header[18];
        file.read((char*)header, 18);
        data.w = header[12] | (header[13] << 8);
        data.h = header[14] | (header[15] << 8);
        int bpp = header[16];
        data.pixels.resize(data.w * data.h);
        for (int i = 0; i < data.w * data.h; i++) {
            uint8_t b, g, r, a = 255;
            file.read((char*)&b, 1);
            file.read((char*)&g, 1);
            file.read((char*)&r, 1);
            if (bpp == 32) file.read((char*)&a, 1);
            data.pixels[i] = (a << 24) | (r << 16) | (g << 8) | b;
        }
        file.close();
        return data;
    }

    void loadOBJ(const std::string& path, std::vector<Vertex>& out_vertices) {
        std::ifstream file(path);
        std::vector<Vec3> temp_v;
        std::vector<std::pair<float, float>> temp_uv;
        std::string line;
        while (std::getline(file, line)) {
            std::istringstream iss(line);
            std::string type;
            iss >> type;
            if (type == "v") {
                Vec3 v; iss >> v.x >> v.y >> v.z;
                temp_v.push_back(v);
            } else if (type == "vt") {
                float u, v; iss >> u >> v;
                temp_uv.push_back({u, v});
            } else if (type == "f") {
                for (int i = 0; i < 3; i++) {
                    std::string segment;
                    iss >> segment;
                    int v_idx = std::stoi(segment.substr(0, segment.find('/'))) - 1;
                    out_vertices.push_back({temp_v[v_idx], 0, 0, 0, 0, 0});
                }
            }
        }
    }

    bool checkCollision(Vec3 p1, float pr, float ph, Vec3 o, Collider col) {
        if (col.type == COLLIDER_NONE) return false;
        
        float dx = p1.x - o.x;
        float dy = p1.y - o.y;
        float dz = p1.z - o.z;
        float distSq = dx*dx + dy*dy + dz*dz;
        
        if (distSq > 400.0f) return false;

        if (col.type == COLLIDER_BOX) {
            bool cx = (p1.x + pr > o.x - col.size.x) && (p1.x - pr < o.x + col.size.x);
            bool cy = (p1.y > o.y - col.size.y) && (p1.y - ph < o.y + col.size.y);
            bool cz = (p1.z + pr > o.z - col.size.z) && (p1.z - pr < o.z + col.size.z);
            return cx && cy && cz;
        }
        
        if (col.type == COLLIDER_SPHERE) {
            float rSum = pr + col.size.x;
            return distSq < (rSum * rSum);
        }
        
        if (col.type == COLLIDER_CYLINDER) {
            float d2 = dx*dx + dz*dz;
            float rSum = pr + col.size.x;
            return (d2 < rSum*rSum) && (p1.y > o.y - col.size.y) && (p1.y - ph < o.y + col.size.y);
        }

        if (col.type == COLLIDER_MESH) {
            for (size_t i = 0; i < col.mesh_vertices.size(); i += 3) {
                Vec3 v0 = col.mesh_vertices[i] + o;
                Vec3 v1 = col.mesh_vertices[i+1] + o;
                Vec3 v2 = col.mesh_vertices[i+2] + o;
                Vec3 edge1 = v1 - v0;
                Vec3 edge2 = v2 - v0;
                Vec3 normal = edge1.cross(edge2).normalize();
                float dist = (p1 - v0).dot(normal);
                if (fabs(dist) < pr) return true;
            }
        }
        return false;
    }

    void drawTriangle(Point2D p1, Point2D p2, Point2D p3, uint32_t color, uint32_t* tex = nullptr, int tw = 0, int th = 0) {
        if (p1.y > p2.y) std::swap(p1, p2);
        if (p1.y > p3.y) std::swap(p1, p3);
        if (p2.y > p3.y) std::swap(p2, p3);

        float inv_z1 = 1.0f / p1.z;
        float inv_z2 = 1.0f / p2.z;
        float inv_z3 = 1.0f / p3.z;

        float u1 = p1.u * inv_z1, v1 = p1.v * inv_z1;
        float u2 = p2.u * inv_z2, v2 = p2.v * inv_z2;
        float u3 = p3.u * inv_z3, v3 = p3.v * inv_z3;

        int y_start = std::max(0, (int)ceil(p1.y));
        int y_end = std::min(sh - 1, (int)ceil(p3.y));

        for (int y = y_start; y < y_end; y++) {
            float t1 = (float)(y - p1.y) / (p3.y - p1.y + 0.00001f);
            bool side = (y < p2.y);
            float t2 = side ? (float)(y - p1.y) / (p2.y - p1.y + 0.00001f) : (float)(y - p2.y) / (p3.y - p2.y + 0.00001f);

            Point2D a, b;
            a.x = p1.x + (p3.x - p1.x) * t1;
            a.z = inv_z1 + (inv_z3 - inv_z1) * t1;
            a.u = u1 + (u3 - u1) * t1;
            a.v = v1 + (v3 - v1) * t1;
            a.light = p1.light + (p3.light - p1.light) * t1;

            if (side) {
                b.x = p1.x + (p2.x - p1.x) * t2;
                b.z = inv_z1 + (inv_z2 - inv_z1) * t2;
                b.u = u1 + (u2 - u1) * t2;
                b.v = v1 + (v2 - v1) * t2;
                b.light = p1.light + (p2.light - p1.light) * t2;
            } else {
                b.x = p2.x + (p3.x - p2.x) * t2;
                b.z = inv_z2 + (inv_z3 - inv_z2) * t2;
                b.u = u2 + (u3 - u2) * t2;
                b.v = v2 + (v3 - v2) * t2;
                b.light = p2.light + (p3.light - p2.light) * t2;
            }

            if (a.x > b.x) std::swap(a, b);

            int x_start = std::max(0, (int)ceil(a.x));
            int x_end = std::min(sw - 1, (int)ceil(b.x));

            for (int x = x_start; x < x_end; x++) {
                float tx = (float)(x - a.x) / (b.x - a.x + 0.00001f);
                float iz = a.z + (b.z - a.z) * tx;
                float z = 1.0f / iz;

                if (z < zBuffer[y * sw + x]) {
                    float l = a.light + (b.light - a.light) * tx;
                    uint32_t finalColor = color;

                    if (tex) {
                        float curr_u = (a.u + (b.u - a.u) * tx) * z;
                        float curr_v = (a.v + (b.v - a.v) * tx) * z;
                        int tx_idx = std::abs((int)(curr_u * (tw - 1))) % tw;
                        int ty_idx = std::abs((int)(curr_v * (th - 1))) % th;
                        uint32_t sampled = tex[ty_idx * tw + tx_idx];
                        if (((sampled >> 24) & 0xFF) < 128) continue;
                        
                        uint8_t r = (((sampled >> 16) & 0xFF) * ((color >> 16) & 0xFF) / 255) * l;
                        uint8_t g = (((sampled >> 8) & 0xFF) * ((color >> 8) & 0xFF) / 255) * l;
                        uint8_t b_c = ((sampled & 0xFF) * (color & 0xFF) / 255) * l;
                        finalColor = (255 << 24) | (r << 16) | (g << 8) | b_c;
                    } else {
                        uint8_t r = ((color >> 16) & 0xFF) * l;
                        uint8_t g = ((color >> 8) & 0xFF) * l;
                        uint8_t b_c = (color & 0xFF) * l;
                        finalColor = (255 << 24) | (r << 16) | (g << 8) | b_c;
                    }

                    zBuffer[y * sw + x] = z;
                    frameBuffer[y * sw + x] = finalColor;
                }
            }
        }
    }

    void updateDelta() {
        uint32_t curr = SDL_GetTicks();
        deltaTime = (curr - last_tick) / 1000.0f;
        last_tick = curr;
    }

    void clear(uint32_t color) {
        std::fill(frameBuffer, frameBuffer + sw * sh, color);
        std::fill(zBuffer, zBuffer + sw * sh, 100000.0f);
    }

    void present() {
        SDL_UpdateTexture(screenTexture, NULL, frameBuffer, sw * 4);
        SDL_RenderCopy(renderer, screenTexture, NULL, NULL);
        SDL_RenderPresent(renderer);
    }

    ~Core() {
        delete[] frameBuffer;
        delete[] zBuffer;
        SDL_DestroyTexture(screenTexture);
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
    }
};

#endif
