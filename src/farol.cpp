// ============================================================
//  farol.cpp  (parte 5 de 6) - PROGRAMA COMPLETO: ray caster + PICK + INTERFACE GRAFICA
//  (janela do Windows, sem bibliotecas)
//
//  Este arquivo traz TUDO: o ray caster das outras partes + a janela.
//
//  Arquivos usados (procurados na pasta do programa, em assets/ ou ../assets/):
//     areia.bmp, listras.bmp, estrela.obj, WoodenBoat.obj, beach_ball.obj,
//     beach_ball.bmp, Rock_1.OBJ e Rock_1.bmp
//
//  Compilar (MinGW / g++ no Windows):
//     g++ -O2 -std=gnu++11 farol.cpp -o farol.exe -mwindows -lgdi32 -lcomctl32 -lcomdlg32
//  Rodar:  farol.exe   (de dois cliques, ou .\farol.exe)
// ============================================================
#define _WIN32_WINNT 0x0601
#define _WIN32_IE 0x0600
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <commctrl.h>
#include <commdlg.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include <map>

const double INF = std::numeric_limits<double>::infinity();
const double EPS = 1e-4;
const double PI  = 3.14159265358979323846;

// ------------------------------------------------------------
// Onde procurar texturas e modelos (.bmp / .obj).
//   Tenta, em ordem: a pasta atual, assets/ e ../assets/ (rodando da raiz do
//   projeto ou de build/) e, por fim, a pasta assets/ do código-fonte, cujo
//   caminho o CMake passa em ASSETS_DIR. Assim o programa acha os arquivos
//   mesmo que eles não estejam ao lado do executável.
// ------------------------------------------------------------
#ifndef ASSETS_DIR
#define ASSETS_DIR "assets"
#endif
static std::string findAsset(const std::string& nome) {
    const std::string pastas[] = {"", "assets/", "../assets/", "../../assets/", std::string(ASSETS_DIR) + "/"};
    for (const std::string& p : pastas) {
        std::ifstream f((p + nome).c_str(), std::ios::binary);
        if (f) return p + nome;
    }
    return nome;   // não achou: devolve o nome puro (o carregamento falha e o aviso aparece)
}

// ------------------------------------------------------------
// 1) Vetor 3D
// ------------------------------------------------------------
struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() {}
    Vec3(double x, double y, double z) : x(x), y(y), z(z) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s)      const { return {x * s, y * s, z * s}; }
    Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
    Vec3 operator-()              const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
};
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double length(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 normalize(const Vec3& a) { return a * (1.0 / length(a)); }
Vec3 reflect(const Vec3& I, const Vec3& N) { return I - N * (2.0 * dot(I, N)); }
double minOf(double a, double b) { return a < b ? a : b; }
double maxOf(double a, double b) { return a > b ? a : b; }

struct Ray {
    Vec3 origin, dir;
    Vec3 at(double t) const { return origin + dir * t; }
};

// ------------------------------------------------------------
// 2) MATRIZ 4x4 (coordenadas homogêneas) e as TRANSFORMAÇÕES
//    Um ponto (x,y,z) vira (x,y,z,1); uma direção vira (x,y,z,0).
//    Por isso a translação mexe nos pontos mas não nas direções.
// ------------------------------------------------------------
struct Mat4 {
    double m[4][4];
    Mat4() { for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) m[i][j] = (i == j) ? 1 : 0; }

    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) {
                double s = 0;
                for (int k = 0; k < 4; k++) s += m[i][k] * o.m[k][j];
                r.m[i][j] = s;
            }
        return r;
    }
    Vec3 point(const Vec3& p) const {      // w = 1
        return {m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
                m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
                m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]};
    }
    Vec3 dir(const Vec3& d) const {        // w = 0
        return {m[0][0] * d.x + m[0][1] * d.y + m[0][2] * d.z,
                m[1][0] * d.x + m[1][1] * d.y + m[1][2] * d.z,
                m[2][0] * d.x + m[2][1] * d.y + m[2][2] * d.z};
    }
    // Normais se transformam com a TRANSPOSTA DA INVERSA. Chame isto em cima da matriz inversa.
    Vec3 normalFromInverse(const Vec3& n) const {
        return {m[0][0] * n.x + m[1][0] * n.y + m[2][0] * n.z,
                m[0][1] * n.x + m[1][1] * n.y + m[2][1] * n.z,
                m[0][2] * n.x + m[1][2] * n.y + m[2][2] * n.z};
    }
    // Inversa por eliminação de Gauss-Jordan
    Mat4 inverse() const {
        double a[4][8];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) { a[i][j] = m[i][j]; a[i][j + 4] = (i == j) ? 1 : 0; }
        for (int c = 0; c < 4; c++) {
            int p = c;
            for (int r = c + 1; r < 4; r++) if (std::fabs(a[r][c]) > std::fabs(a[p][c])) p = r;
            for (int j = 0; j < 8; j++) { double t = a[c][j]; a[c][j] = a[p][j]; a[p][j] = t; }
            double d = a[c][c];
            if (std::fabs(d) < 1e-12) return Mat4();   // matriz singular (não deveria acontecer)
            for (int j = 0; j < 8; j++) a[c][j] /= d;
            for (int r = 0; r < 4; r++) {
                if (r == c) continue;
                double f = a[r][c];
                for (int j = 0; j < 8; j++) a[r][j] -= f * a[c][j];
            }
        }
        Mat4 inv;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) inv.m[i][j] = a[i][j + 4];
        return inv;
    }
};

// ---- Translação ----
Mat4 translation(Vec3 t) {
    Mat4 r; r.m[0][3] = t.x; r.m[1][3] = t.y; r.m[2][3] = t.z; return r;
}
// ---- Escala ----
Mat4 scaling(Vec3 s) {
    Mat4 r; r.m[0][0] = s.x; r.m[1][1] = s.y; r.m[2][2] = s.z; return r;
}
// ---- Rotação em torno dos eixos X, Y ou Z (ângulo em graus) ----
Mat4 rotationX(double deg) {
    double c = std::cos(deg * PI / 180), s = std::sin(deg * PI / 180);
    Mat4 r; r.m[1][1] = c; r.m[1][2] = -s; r.m[2][1] = s; r.m[2][2] = c; return r;
}
Mat4 rotationY(double deg) {
    double c = std::cos(deg * PI / 180), s = std::sin(deg * PI / 180);
    Mat4 r; r.m[0][0] = c; r.m[0][2] = s; r.m[2][0] = -s; r.m[2][2] = c; return r;
}
Mat4 rotationZ(double deg) {
    double c = std::cos(deg * PI / 180), s = std::sin(deg * PI / 180);
    Mat4 r; r.m[0][0] = c; r.m[0][1] = -s; r.m[1][0] = s; r.m[1][1] = c; return r;
}

// ---- Rotação em torno de um EIXO ARBITRÁRIO usando QUATÉRNIOS ----
//  Quatérnio q = (w, x, y, z) = (cos(θ/2), sen(θ/2) * eixo_unitário)
struct Quat {
    double w, x, y, z;
    static Quat fromAxisAngle(Vec3 axis, double deg) {
        double half = deg * PI / 180 / 2;
        Vec3 a = normalize(axis);
        double s = std::sin(half);
        return {std::cos(half), a.x * s, a.y * s, a.z * s};
    }
    Mat4 toMatrix() const {            // matriz de rotação equivalente ao quatérnio
        Mat4 r;
        r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y - w * z);     r.m[0][2] = 2 * (x * z + w * y);
        r.m[1][0] = 2 * (x * y + w * z);     r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z - w * x);
        r.m[2][0] = 2 * (x * z - w * y);     r.m[2][1] = 2 * (y * z + w * x);     r.m[2][2] = 1 - 2 * (x * x + y * y);
        return r;
    }
};

// ---- Cisalhamento (shear):  x' = x + sxy*y + sxz*z   etc. ----
Mat4 shearing(double sxy, double sxz, double syx, double syz, double szx, double szy) {
    Mat4 r;
    r.m[0][1] = sxy; r.m[0][2] = sxz;
    r.m[1][0] = syx; r.m[1][2] = syz;
    r.m[2][0] = szx; r.m[2][1] = szy;
    return r;
}

// ---- Espelho em relação a um plano QUALQUER (ponto p0 + normal n) ----
//  p' = p - 2 * (n·(p - p0)) * n
Mat4 mirrorPlane(Vec3 p0, Vec3 normal) {
    Vec3 n = normalize(normal);
    double d = dot(n, p0);
    double nn[3] = {n.x, n.y, n.z};
    Mat4 r;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) r.m[i][j] = ((i == j) ? 1 : 0) - 2 * nn[i] * nn[j];
        r.m[i][3] = 2 * d * nn[i];
    }
    return r;
}

// Aplica uma transformação "em torno de um ponto" (em vez da origem):  T(p) * A * T(-p)
Mat4 around(const Mat4& A, Vec3 p) { return translation(p) * A * translation(-p); }

// ------------------------------------------------------------
// 3) Câmera com 3 tipos de projeção
//    Eye / At / Up   -> posição, ponto para onde olha, e "cima"
//    d               -> distância focal (câmera até a janela)
//    xmin..ymax      -> a JANELA, em coordenadas de câmera (define o campo de visão)
// ------------------------------------------------------------
enum Projection { PERSPECTIVE, ORTHOGRAPHIC, OBLIQUE };

struct Camera {
    Vec3 eye{5, 6.5, 15.5}, at{5, 2.6, 4.5}, up{0, 1, 0};
    double d = 5.0;
    double xmin = -2.6, xmax = 2.6, ymin = -2.6, ymax = 2.6;
    Projection proj = PERSPECTIVE;
    double obliqueAngle = 45;        // ângulo (graus) em que o eixo de profundidade "foge" na tela
    double obliqueScale = 0.5;       // 0.5 = projeção "cabinet", 1.0 = "cavalier"
    Vec3 u, v, w;

    void updateBasis() {
        w = normalize(eye - at);     // eixo z da câmera (aponta para TRÁS da câmera)
        u = normalize(cross(up, w)); // eixo x da câmera (direita)
        v = cross(w, u);             // eixo y da câmera (cima)
    }
    Ray rayForPixel(int i, int j, int W, int H) const {
        double px = xmin + (i + 0.5) * (xmax - xmin) / W;
        double py = ymax - (j + 0.5) * (ymax - ymin) / H;
        if (proj == PERSPECTIVE)                       // todos os raios saem do Eye
            return {eye, normalize(u * px + v * py - w * d)};

        Vec3 origin = eye + u * px + v * py;           // nas projeções paralelas, o raio nasce na janela
        if (proj == ORTHOGRAPHIC)                      // raios todos paralelos e perpendiculares à janela
            return {origin, -w};

        // OBLÍQUA: raios paralelos, mas INCLINADOS em relação à janela
        double a = obliqueAngle * PI / 180;
        Vec3 dir = -w - u * (obliqueScale * std::cos(a)) - v * (obliqueScale * std::sin(a));
        return {origin, normalize(dir)};
    }
};

// ------------------------------------------------------------
// 4) TEXTURA: imagem carregada de um .bmp de 24 bits.
//    sample(u,v) devolve a cor, com interpolação bilinear e repetição (tiling).
// ------------------------------------------------------------
struct Texture {
    int w = 0, h = 0;
    std::vector<Vec3> px;     // linha 0 = topo da imagem

    bool loadBMP(const char* path) {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (d.size() < 54 || d[0] != 'B' || d[1] != 'M') return false;
        auto rd32 = [&](int p) { return (int32_t)((uint32_t)d[p] | ((uint32_t)d[p + 1] << 8) |
                                                  ((uint32_t)d[p + 2] << 16) | ((uint32_t)d[p + 3] << 24)); };
        int off = rd32(10), W = rd32(18), H = rd32(22);
        int bpp = d[28] | (d[29] << 8), comp = rd32(30);
        if (bpp != 24 || comp != 0 || W <= 0 || H == 0) return false;
        bool bottomUp = H > 0;
        if (H < 0) H = -H;
        int rowSize = (3 * W + 3) & ~3;
        if ((size_t)off + (size_t)rowSize * H > d.size()) return false;
        w = W; h = H; px.assign(W * H, Vec3());
        for (int y = 0; y < H; y++) {
            int src = bottomUp ? (H - 1 - y) : y;
            for (int x = 0; x < W; x++) {
                int p = off + src * rowSize + 3 * x;
                px[y * W + x] = Vec3(d[p + 2] / 255.0, d[p + 1] / 255.0, d[p] / 255.0);
            }
        }
        return true;
    }

    Vec3 texel(int x, int y) const {                    // com repetição nas bordas
        x = ((x % w) + w) % w; y = ((y % h) + h) % h;
        return px[y * w + x];
    }
    Vec3 sample(double u, double v) const {
        u -= std::floor(u); v -= std::floor(v);         // repete a textura
        double x = u * w - 0.5, y = (1.0 - v) * h - 0.5;
        int x0 = (int)std::floor(x), y0 = (int)std::floor(y);
        double fx = x - x0, fy = y - y0;
        Vec3 top = texel(x0, y0) * (1 - fx) + texel(x0 + 1, y0) * fx;
        Vec3 bot = texel(x0, y0 + 1) * (1 - fx) + texel(x0 + 1, y0 + 1) * fx;
        return top * (1 - fy) + bot * fy;
    }
};

// ------------------------------------------------------------
// 5) Material (com textura opcional)
// ------------------------------------------------------------
struct Material {
    Vec3 ka, kd, ks;
    double shininess;
    Vec3 ke;
    const Texture* tex;       // se != nullptr, a cor vem da textura
    double kr = 0;            // REFLEXÃO tipo espelho: 0 = nada, 1 = espelho perfeito (usado no mar)
    std::string nome;         // nome do material (aparece no quadro de info ao clicar no objeto)
    Material() : shininess(1), tex(nullptr) {}
    Material(Vec3 ka, Vec3 kd, Vec3 ks, double sh, Vec3 ke = Vec3(0, 0, 0))
        : ka(ka), kd(kd), ks(ks), shininess(sh), ke(ke), tex(nullptr) {}
};

// ------------------------------------------------------------
// 6) Objetos. NOVIDADE: cada objeto tem uma matriz M (local -> mundo).
//    Truque clássico: em vez de mexer na geometria, transformamos o RAIO
//    para o espaço do objeto com a inversa de M, fazemos a interseção lá
//    (onde o objeto é simples) e levamos o resultado de volta ao mundo.
// ------------------------------------------------------------
struct Object;
struct Hit {
    double t = INF;
    Vec3 point, normal;
    const Object* obj = nullptr;
    double u = 0, v = 0;         // coordenadas de textura
    bool hasUV = false;
};

struct Object {
    std::string name;
    Material mat;
    Mat4 M, Minv;                // M: local -> mundo,  Minv: mundo -> local
    bool castsShadow = true;     // false para lâmpadas (a fonte de luz não deve bloquear a própria luz)
    virtual ~Object() {}

    // Aplica uma nova transformação POR CIMA das já feitas
    void apply(const Mat4& A) { M = A * M; Minv = M.inverse(); updateBox(); }

    // CAIXA NO MUNDO (aceleração): antes de transformar o raio e testar o objeto de verdade,
    // vê se o raio passa pela caixa que envolve o objeto. A maioria dos raios não passa,
    // e aí o teste caro (cilindro, cone, malha...) nem é feito.
    Vec3 wlo, whi;
    bool hasBox = false;
    void updateBox() { hasBox = bounds(wlo, whi); }
    bool hitsWorldBox(const Ray& r) const {
        if (!hasBox) return true;
        double t0 = 0, t1 = INF;
        const double o[3] = {r.origin.x, r.origin.y, r.origin.z}, d[3] = {r.dir.x, r.dir.y, r.dir.z};
        const double l[3] = {wlo.x, wlo.y, wlo.z}, h[3] = {whi.x, whi.y, whi.z};
        for (int i = 0; i < 3; i++) {
            if (std::fabs(d[i]) < 1e-12) { if (o[i] < l[i] - EPS || o[i] > h[i] + EPS) return false; continue; }
            double ta = (l[i] - EPS - o[i]) / d[i], tb = (h[i] + EPS - o[i]) / d[i];
            if (ta > tb) { double tmp = ta; ta = tb; tb = tmp; }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            if (t0 > t1) return false;
        }
        return true;
    }

    // Versão rápida do teste da caixa: recebe 1/direção já calculado (uma vez por raio, e não
    // uma vez por objeto) e descarta a caixa se ela começa depois de tMax (mais longe que o
    // melhor acerto até agora, ou que a luz no caso da sombra).
    bool boxHitFast(const Ray& r, const double inv[3], double tMax) const {
        if (!hasBox) return true;
        double t0 = 0, t1 = tMax;
        const double o[3] = {r.origin.x, r.origin.y, r.origin.z};
        const double l[3] = {wlo.x - EPS, wlo.y - EPS, wlo.z - EPS}, h[3] = {whi.x + EPS, whi.y + EPS, whi.z + EPS};
        for (int i = 0; i < 3; i++) {
            double ta = (l[i] - o[i]) * inv[i], tb = (h[i] - o[i]) * inv[i];
            if (ta > tb) { double tmp = ta; ta = tb; tb = tmp; }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            if (t0 > t1) return false;
        }
        return true;
    }

    bool intersect(const Ray& r, Hit& h) const {
        if (!hitsWorldBox(r)) return false;
        return intersectAfterBox(r, h);
    }
    bool intersectAfterBox(const Ray& r, Hit& h) const {
        Ray lr{Minv.point(r.origin), Minv.dir(r.dir)};     // raio no espaço local (dir NÃO normalizada)
        Hit lh;
        if (!intersectLocal(lr, lh)) return false;
        h = lh;                                            // t é o mesmo no local e no mundo
        h.point = r.at(lh.t);
        h.normal = normalize(Minv.normalFromInverse(lh.normal));
        h.obj = this;
        return true;
    }

    virtual bool intersectLocal(const Ray& r, Hit& h) const = 0;
    virtual bool localBounds(Vec3& lo, Vec3& hi) const { return false; }

    // Caixa que envolve o objeto NO MUNDO (transforma os 8 cantos da caixa local)
    bool bounds(Vec3& lo, Vec3& hi) const {
        Vec3 l, h;
        if (!localBounds(l, h)) return false;
        lo = Vec3(INF, INF, INF); hi = Vec3(-INF, -INF, -INF);
        for (int i = 0; i < 8; i++) {
            Vec3 c((i & 1) ? h.x : l.x, (i & 2) ? h.y : l.y, (i & 4) ? h.z : l.z);
            Vec3 p = M.point(c);
            lo = Vec3(minOf(lo.x, p.x), minOf(lo.y, p.y), minOf(lo.z, p.z));
            hi = Vec3(maxOf(hi.x, p.x), maxOf(hi.y, p.y), maxOf(hi.z, p.z));
        }
        return true;
    }
};

// ---------- Esfera ----------
struct Sphere : Object {
    Vec3 center;
    double radius;
    Sphere(std::string n, Vec3 c, double r, Material m) { name = n; center = c; radius = r; mat = m; }

    bool intersectLocal(const Ray& r, Hit& h) const override {
        Vec3 oc = r.origin - center;
        double a = dot(r.dir, r.dir);                      // não é 1 se houve escala
        double b = dot(oc, r.dir);
        double c = dot(oc, oc) - radius * radius;
        double disc = b * b - a * c;
        if (disc < 0) return false;
        double s = std::sqrt(disc);
        double t = (-b - s) / a;
        if (t < EPS) t = (-b + s) / a;
        if (t < EPS) return false;
        Vec3 p = r.at(t), rel = p - center;
        h.t = t; h.point = p; h.normal = normalize(rel);
        double cy = rel.y / radius; if (cy > 1) cy = 1; if (cy < -1) cy = -1;
        h.u = 0.5 + std::atan2(rel.z, rel.x) / (2 * PI);
        h.v = std::acos(cy) / PI;
        h.hasUV = true;
        return true;
    }
    bool localBounds(Vec3& lo, Vec3& hi) const override {
        lo = center - Vec3(radius, radius, radius);
        hi = center + Vec3(radius, radius, radius);
        return true;
    }
};

// ---------- Plano (finito, com textura repetida) ----------
struct Plane : Object {
    Vec3 p0, n, t1, t2;
    Vec3 bmin{-INF, -INF, -INF}, bmax{INF, INF, INF};
    double tileSize = 2.5;      // quantas unidades do mundo ocupa UMA cópia da textura
    Plane(std::string nm, Vec3 p, Vec3 normal, Vec3 lo, Vec3 hi, Material m) {
        name = nm; p0 = p; n = normalize(normal); bmin = lo; bmax = hi; mat = m;
        Vec3 ref = (std::fabs(n.y) < 0.9) ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
        t1 = normalize(cross(n, ref)); t2 = cross(n, t1);  // eixos da textura sobre o plano
    }
    bool intersectLocal(const Ray& r, Hit& h) const override {
        double denom = dot(n, r.dir);
        if (std::fabs(denom) < 1e-9) return false;
        double t = dot(n, p0 - r.origin) / denom;
        if (t < EPS) return false;
        Vec3 p = r.at(t);
        if (p.x < bmin.x || p.x > bmax.x || p.y < bmin.y || p.y > bmax.y ||
            p.z < bmin.z || p.z > bmax.z) return false;
        h.t = t; h.point = p; h.normal = n;
        h.u = dot(p - p0, t1) / tileSize;
        h.v = dot(p - p0, t2) / tileSize;
        h.hasUV = true;
        return true;
    }
    bool localBounds(Vec3& lo, Vec3& hi) const override { lo = bmin; hi = bmax; return true; }
};

Vec3 discExtent(const Vec3& n, double R) {
    return Vec3(R * std::sqrt(maxOf(0.0, 1 - n.x * n.x)),
                R * std::sqrt(maxOf(0.0, 1 - n.y * n.y)),
                R * std::sqrt(maxOf(0.0, 1 - n.z * n.z)));
}

// ---------- Cilindro ----------
struct Cylinder : Object {
    Vec3 base, axis, e1, e2;
    double H, R;
    Cylinder(std::string nm, Vec3 b, Vec3 ax, double h, double r, Material m) {
        name = nm; base = b; axis = normalize(ax); H = h; R = r; mat = m;
        Vec3 ref = (std::fabs(axis.y) < 0.9) ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
        e1 = normalize(cross(axis, ref)); e2 = cross(axis, e1);   // referência para o ângulo da textura
    }

    bool intersectLocal(const Ray& r, Hit& hit) const override {
        double best = INF;
        Vec3 bestN;
        double bu = 0, bv = 0; bool bHasUV = false;

        Vec3 w = r.origin - base;
        double dd = dot(r.dir, axis), wd = dot(w, axis);
        Vec3 Dp = r.dir - axis * dd, Wp = w - axis * wd;
        double a = dot(Dp, Dp), b = 2 * dot(Dp, Wp), c = dot(Wp, Wp) - R * R;
        if (a > 1e-12) {
            double disc = b * b - 4 * a * c;
            if (disc >= 0) {
                double s = std::sqrt(disc);
                double ts[2] = {(-b - s) / (2 * a), (-b + s) / (2 * a)};
                for (int k = 0; k < 2; k++) {
                    double t = ts[k];
                    if (t > EPS && t < best) {
                        double height = wd + t * dd;
                        if (height >= 0 && height <= H) {
                            best = t; bestN = normalize(Wp + Dp * t);
                            Vec3 rad = Wp + Dp * t;                               // vetor radial
                            bu = std::atan2(dot(rad, e2), dot(rad, e1)) / (2 * PI) + 0.5;
                            bv = height / H;
                            bHasUV = true;
                        }
                    }
                }
            }
        }
        for (int k = 0; k < 2; k++) {
            Vec3 center = (k == 0) ? base : base + axis * H;
            Vec3 n = (k == 0) ? -axis : axis;
            double denom = dot(n, r.dir);
            if (std::fabs(denom) < 1e-12) continue;
            double t = dot(n, center - r.origin) / denom;
            if (t > EPS && t < best) {
                Vec3 d = r.at(t) - center;
                if (dot(d, d) <= R * R) { best = t; bestN = n; bHasUV = false; }
            }
        }
        if (best == INF) return false;
        hit.t = best; hit.point = r.at(best); hit.normal = bestN;
        hit.u = bu; hit.v = bv; hit.hasUV = bHasUV;
        return true;
    }
    bool localBounds(Vec3& lo, Vec3& hi) const override {
        Vec3 e = discExtent(axis, R), top = base + axis * H;
        lo = Vec3(minOf(base.x, top.x) - e.x, minOf(base.y, top.y) - e.y, minOf(base.z, top.z) - e.z);
        hi = Vec3(maxOf(base.x, top.x) + e.x, maxOf(base.y, top.y) + e.y, maxOf(base.z, top.z) + e.z);
        return true;
    }
};

// ---------- Cone ----------
struct Cone : Object {
    Vec3 base, axis;
    double H, R;
    Cone(std::string nm, Vec3 b, Vec3 ax, double h, double r, Material m) {
        name = nm; base = b; axis = normalize(ax); H = h; R = r; mat = m;
    }

    bool intersectLocal(const Ray& r, Hit& hit) const override {
        double best = INF;
        Vec3 bestN;
        Vec3 apex = base + axis * H;
        Vec3 a = -axis;
        double k = (H * H) / (H * H + R * R);

        Vec3 v = r.origin - apex;
        double da = dot(r.dir, a), va = dot(v, a);
        double qa = da * da - k * dot(r.dir, r.dir);
        double qb = 2 * (va * da - k * dot(v, r.dir));
        double qc = va * va - k * dot(v, v);
        if (std::fabs(qa) > 1e-12) {
            double disc = qb * qb - 4 * qa * qc;
            if (disc >= 0) {
                double s = std::sqrt(disc);
                double ts[2] = {(-qb - s) / (2 * qa), (-qb + s) / (2 * qa)};
                for (int i = 0; i < 2; i++) {
                    double t = ts[i];
                    if (t > EPS && t < best) {
                        double hh = va + t * da;
                        if (hh >= 0 && hh <= H) {
                            Vec3 q = v + r.dir * t;
                            best = t;
                            bestN = normalize(q * k - a * dot(q, a));
                        }
                    }
                }
            }
        }
        double denom = dot(a, r.dir);
        if (std::fabs(denom) > 1e-12) {
            double t = dot(a, base - r.origin) / denom;
            if (t > EPS && t < best) {
                Vec3 d = r.at(t) - base;
                if (dot(d, d) <= R * R) { best = t; bestN = a; }
            }
        }
        if (best == INF) return false;
        hit.t = best; hit.point = r.at(best); hit.normal = bestN;
        return true;
    }
    bool localBounds(Vec3& lo, Vec3& hi) const override {
        Vec3 e = discExtent(axis, R), apex = base + axis * H;
        lo = Vec3(minOf(base.x - e.x, apex.x), minOf(base.y - e.y, apex.y), minOf(base.z - e.z, apex.z));
        hi = Vec3(maxOf(base.x + e.x, apex.x), maxOf(base.y + e.y, apex.y), maxOf(base.z + e.z, apex.z));
        return true;
    }
};

// ---------- Malha de triângulos ----------
// Triângulo. Os campos depois de v0, v1, v2 são OPCIONAIS (vêm do .obj):
//   uv0..uv2 = coordenadas de textura (só x e y são usados)  -> hasUV
//   n0..n2   = normais nos vértices (sombreamento suave)      -> hasN
// Quem cria com {a, b, c} fica com o resto zerado (sem UV, sem normais), como antes.
struct Triangle {
    Vec3 v0, v1, v2;
    Vec3 uv0, uv1, uv2;
    Vec3 n0, n1, n2;
    bool hasUV, hasN;
};

// Teste raio x caixa alinhada aos eixos (método das "fatias"). Só aceita t entre EPS e tMax.
static bool rayBox(const Ray& r, const Vec3& lo, const Vec3& hi, double tMax) {
    double t0 = EPS, t1 = tMax;
    const double o[3] = {r.origin.x, r.origin.y, r.origin.z};
    const double d[3] = {r.dir.x, r.dir.y, r.dir.z};
    const double l[3] = {lo.x, lo.y, lo.z}, h[3] = {hi.x, hi.y, hi.z};
    for (int i = 0; i < 3; i++) {
        if (std::fabs(d[i]) < 1e-12) { if (o[i] < l[i] || o[i] > h[i]) return false; continue; }
        double ta = (l[i] - o[i]) / d[i], tb = (h[i] - o[i]) / d[i];
        if (ta > tb) { double tmp = ta; ta = tb; tb = tmp; }
        t0 = maxOf(t0, ta); t1 = minOf(t1, tb);
        if (t0 > t1) return false;
    }
    return true;
}

// Interseção raio x triângulo (Möller–Trumbore). Devolve true, o t do acerto e as
// coordenadas baricêntricas (u, v) do ponto: P = (1-u-v)*v0 + u*v1 + v*v2.
static bool hitTriangle(const Ray& r, const Triangle& tr, double& t, double& u, double& v) {
    Vec3 e1 = tr.v1 - tr.v0, e2 = tr.v2 - tr.v0;
    Vec3 p = cross(r.dir, e2);
    double det = dot(e1, p);
    if (std::fabs(det) < 1e-12) return false;       // raio paralelo (ou triângulo degenerado)
    double inv = 1.0 / det;
    Vec3 s = r.origin - tr.v0;
    u = dot(s, p) * inv;
    if (u < 0 || u > 1) return false;
    Vec3 q = cross(s, e1);
    v = dot(r.dir, q) * inv;
    if (v < 0 || u + v > 1) return false;
    t = dot(e2, q) * inv;
    return t > EPS;
}

static double axisOf(const Vec3& v, int a) { return a == 0 ? v.x : (a == 1 ? v.y : v.z); }
static void growBox(Vec3& lo, Vec3& hi, const Vec3& p) {
    lo = Vec3(minOf(lo.x, p.x), minOf(lo.y, p.y), minOf(lo.z, p.z));
    hi = Vec3(maxOf(hi.x, p.x), maxOf(hi.y, p.y), maxOf(hi.z, p.z));
}

struct Mesh : Object {
    std::vector<Triangle> tris;
    Vec3 lo{INF, INF, INF}, hi{-INF, -INF, -INF};

    // BVH (hierarquia de caixas): árvore em que cada nó guarda uma caixa que envolve
    // um grupo de triângulos. O raio só desce nos nós cuja caixa ele acerta, então
    // um modelo .obj com milhares de triângulos testa só algumas dezenas por raio.
    // Folha: count > 0 (triângulos tris[start .. start+count-1]).  Nó interno: left/right.
    struct Node { Vec3 lo, hi; int left = -1, right = -1, start = 0, count = 0; };
    std::vector<Node> bvh;      // vazio = sem BVH (testa todos os triângulos, como antes)

    Mesh(std::string nm, Material m) { name = nm; mat = m; }
    void addTriangle(Vec3 a, Vec3 b, Vec3 c) { tris.push_back({a, b, c}); bvh.clear(); updateBox(); }
    void addQuad(Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
        tris.push_back({a, b, c}); tris.push_back({a, c, d}); bvh.clear(); updateBox();
    }
    void updateBox() {
        lo = Vec3(INF, INF, INF); hi = Vec3(-INF, -INF, -INF);
        for (const Triangle& t : tris) { growBox(lo, hi, t.v0); growBox(lo, hi, t.v1); growBox(lo, hi, t.v2); }
    }

    // Monta a BVH dividindo os triângulos ao meio no eixo em que eles estão mais espalhados
    int buildNode(int start, int end) {
        Node n;
        n.lo = Vec3(INF, INF, INF); n.hi = Vec3(-INF, -INF, -INF);
        Vec3 clo = n.lo, chi = n.hi;                       // caixa dos centroides
        for (int i = start; i < end; i++) {
            const Triangle& t = tris[i];
            growBox(n.lo, n.hi, t.v0); growBox(n.lo, n.hi, t.v1); growBox(n.lo, n.hi, t.v2);
            growBox(clo, chi, (t.v0 + t.v1 + t.v2) * (1.0 / 3.0));
        }
        int id = (int)bvh.size();
        bvh.push_back(n);
        if (end - start <= 4) { bvh[id].start = start; bvh[id].count = end - start; return id; }

        Vec3 ext = chi - clo;
        int axis = (ext.x > ext.y && ext.x > ext.z) ? 0 : (ext.y > ext.z ? 1 : 2);
        int mid = (start + end) / 2;
        std::nth_element(tris.begin() + start, tris.begin() + mid, tris.begin() + end,
                         [axis](const Triangle& a, const Triangle& b) {
                             return axisOf(a.v0 + a.v1 + a.v2, axis) < axisOf(b.v0 + b.v1 + b.v2, axis);
                         });
        int l = buildNode(start, mid);
        int r = buildNode(mid, end);
        bvh[id].left = l; bvh[id].right = r;              // (por índice: o vector pode ter crescido)
        return id;
    }
    void buildBVH() { bvh.clear(); if (!tris.empty()) buildNode(0, (int)tris.size()); }

    bool hitsBox(const Ray& r) const { return rayBox(r, lo, hi, INF); }

    bool intersectLocal(const Ray& r, Hit& hit) const override {
        if (!hitsBox(r)) return false;
        double best = INF;
        const Triangle* bestTri = nullptr;
        double bu = 0, bv = 0, u, v;                      // baricêntricas do melhor acerto
        if (bvh.empty()) {                                 // malha pequena: testa tudo
            for (const Triangle& tr : tris) {
                double t;
                if (hitTriangle(r, tr, t, u, v) && t < best) { best = t; bestTri = &tr; bu = u; bv = v; }
            }
        } else {                                           // malha com BVH: percorre a árvore
            int stack[64], sp = 0;
            stack[sp++] = 0;
            while (sp > 0) {
                const Node& n = bvh[stack[--sp]];
                if (!rayBox(r, n.lo, n.hi, best)) continue;   // caixa errada ou mais longe que o melhor
                if (n.count > 0) {
                    for (int i = n.start; i < n.start + n.count; i++) {
                        double t;
                        if (hitTriangle(r, tris[i], t, u, v) && t < best) { best = t; bestTri = &tris[i]; bu = u; bv = v; }
                    }
                } else {
                    stack[sp++] = n.left;
                    stack[sp++] = n.right;
                }
            }
        }
        if (!bestTri) return false;
        hit.t = best; hit.point = r.at(best);
        const Triangle& T = *bestTri;
        double w0 = 1 - bu - bv;
        if (T.hasN)      // sombreamento SUAVE: interpola as normais dos vértices
            hit.normal = normalize(T.n0 * w0 + T.n1 * bu + T.n2 * bv);
        else             // sombreamento facetado: normal da face
            hit.normal = normalize(cross(T.v1 - T.v0, T.v2 - T.v0));
        if (T.hasUV) {   // coordenada de textura do ponto (interpolada)
            Vec3 uv = T.uv0 * w0 + T.uv1 * bu + T.uv2 * bv;
            hit.u = uv.x; hit.v = uv.y; hit.hasUV = true;
        }
        return true;
    }
    bool localBounds(Vec3& l, Vec3& h) const override { l = lo; h = hi; return !tris.empty(); }
};

// ------------------------------------------------------------
// CARREGADOR DE MODELOS .OBJ (formato de texto do Wavefront)
//   Lê só o que o ray caster usa:
//     v x y z        -> vértice
//     f a b c ...    -> face (triângulo, quadrado ou polígono, que vira um "leque" de triângulos)
//   Aceita as faces nos formatos  a,  a/t,  a/t/n,  a//n  e índices negativos.
//     vt u v         -> coordenada de textura (a textura em si vem do Material)
//     vn x y z       -> normal de vértice (sombreamento suave)
//   O resto (o, g, usemtl, s, mtllib...) é ignorado: a cor vem do Material.
//
//   Normalização (tamanho > 0): o modelo é centralizado em x e z, apoiado em y = 0
//   e escalado para que o seu maior lado meça 'tamanho'. Assim um .obj de qualquer
//   escala chega "do tamanho certo" e depois é posicionado com apply(...),
//   igual às outras malhas.  tamanho <= 0 mantém as coordenadas do arquivo.
//
//   Devolve o número de triângulos lidos (0 = arquivo não encontrado ou sem faces).
// ------------------------------------------------------------
int loadOBJ(Mesh& m, const char* path, double tamanho = 1.0) {
    std::ifstream f(path);
    if (!f) return 0;
    std::vector<Vec3> vs, vts, vns;
    std::vector<Triangle> novos;
    std::string line;
    while (std::getline(f, line)) {
        std::istringstream ss(line);
        std::string tag;
        if (!(ss >> tag)) continue;                       // linha vazia
        if (tag == "v") {
            double x, y, z;
            if (ss >> x >> y >> z) vs.push_back(Vec3(x, y, z));
        } else if (tag == "vt") {                         // coordenada de textura
            double u = 0, v = 0;
            if (ss >> u) { ss >> v; vts.push_back(Vec3(u, v, 0)); }
        } else if (tag == "vn") {                         // normal de vértice
            double x, y, z;
            if (ss >> x >> y >> z) vns.push_back(Vec3(x, y, z));
        } else if (tag == "f") {
            // cada canto da face é  v,  v/t,  v/t/n  ou  v//n  (índices a partir de 1; negativo = do fim)
            std::vector<int> iv, it, in;
            std::string tok;
            bool ok = true;
            while (ss >> tok) {
                int idx[3] = {0, 0, 0}, campo = 0;
                std::string num;
                for (size_t c = 0; c <= tok.size() && campo < 3; c++) {
                    if (c == tok.size() || tok[c] == '/') {
                        idx[campo++] = num.empty() ? 0 : std::atoi(num.c_str());
                        num.clear();
                    } else num += tok[c];
                }
                auto fix = [](int i, size_t n) { return (i < 0) ? (int)n + i : i - 1; };
                int a = fix(idx[0], vs.size());
                if (idx[0] == 0 || a < 0 || a >= (int)vs.size()) { ok = false; break; }   // inválido: descarta a face
                int t = idx[1] ? fix(idx[1], vts.size()) : -1;
                int n = idx[2] ? fix(idx[2], vns.size()) : -1;
                if (t >= (int)vts.size()) t = -1;
                if (n >= (int)vns.size()) n = -1;
                iv.push_back(a); it.push_back(t); in.push_back(n);
            }
            if (!ok) continue;
            for (size_t k = 1; k + 1 < iv.size(); k++) {  // polígono -> leque de triângulos
                size_t c[3] = {0, k, k + 1};
                Triangle tr = {vs[iv[0]], vs[iv[k]], vs[iv[k + 1]]};
                tr.hasUV = it[c[0]] >= 0 && it[c[1]] >= 0 && it[c[2]] >= 0;
                tr.hasN  = in[c[0]] >= 0 && in[c[1]] >= 0 && in[c[2]] >= 0;
                if (tr.hasUV) { tr.uv0 = vts[it[c[0]]]; tr.uv1 = vts[it[c[1]]]; tr.uv2 = vts[it[c[2]]]; }
                if (tr.hasN)  { tr.n0 = vns[in[c[0]]];  tr.n1 = vns[in[c[1]]];  tr.n2 = vns[in[c[2]]]; }
                novos.push_back(tr);
            }
        }
    }
    if (novos.empty()) return 0;

    if (tamanho > 0) {
        Vec3 blo(INF, INF, INF), bhi(-INF, -INF, -INF);
        for (const Triangle& t : novos) { growBox(blo, bhi, t.v0); growBox(blo, bhi, t.v1); growBox(blo, bhi, t.v2); }
        Vec3 ext = bhi - blo;
        double maior = maxOf(ext.x, maxOf(ext.y, ext.z));
        if (maior < 1e-12) return 0;
        double s = tamanho / maior;
        Vec3 c((blo.x + bhi.x) / 2, blo.y, (blo.z + bhi.z) / 2);   // centro da base
        for (Triangle& t : novos) { t.v0 = (t.v0 - c) * s; t.v1 = (t.v1 - c) * s; t.v2 = (t.v2 - c) * s; }
    }

    m.tris.insert(m.tris.end(), novos.begin(), novos.end());
    m.updateBox();                                        // uma vez só no fim
    m.buildBVH();
    return (int)novos.size();
}

void addBox(Mesh& m, Vec3 a, Vec3 b) {
    Vec3 p[8] = {{a.x, a.y, a.z}, {b.x, a.y, a.z}, {b.x, b.y, a.z}, {a.x, b.y, a.z},
                 {a.x, a.y, b.z}, {b.x, a.y, b.z}, {b.x, b.y, b.z}, {a.x, b.y, b.z}};
    m.addQuad(p[0], p[1], p[2], p[3]);
    m.addQuad(p[4], p[5], p[6], p[7]);
    m.addQuad(p[0], p[1], p[5], p[4]);
    m.addQuad(p[3], p[2], p[6], p[7]);
    m.addQuad(p[0], p[3], p[7], p[4]);
    m.addQuad(p[1], p[2], p[6], p[5]);
}
void addPyramid(Mesh& m, Vec3 a, Vec3 b, double height) {
    Vec3 c0(a.x, a.y, a.z), c1(b.x, a.y, a.z), c2(b.x, a.y, b.z), c3(a.x, a.y, b.z);
    Vec3 top((a.x + b.x) / 2, a.y + height, (a.z + b.z) / 2);
    m.addTriangle(c0, c1, top); m.addTriangle(c1, c2, top);
    m.addTriangle(c2, c3, top); m.addTriangle(c3, c0, top);
    m.addQuad(c0, c1, c2, c3);
}

// ------------------------------------------------------------
// 7) Luzes, cena, sombra e Phong (com textura)
// ------------------------------------------------------------
// Uma struct só para os 3 tipos de luz (a luz AMBIENTE fica na Scene)
struct Light {
    enum Type { LIGHT_POINT, LIGHT_SPOT, LIGHT_DIRECTIONAL } type = LIGHT_POINT;
    Vec3 pos, dir, color;
    double a = 1, b = 0, c = 0;              // atenuação 1/(a + b*d + c*d^2)  (pontual e spot)
    double innerCos = 1, outerCos = 0;       // cones do spot: dentro de inner = luz total, fora de outer = escuro
    std::vector<const Object*> semSombra;    // objetos que NÃO bloqueiam ESTA luz (ex.: o poste do próprio lampião)
    bool enabled = true;                     // checkbox da interface liga/desliga

    // PONTUAL: ilumina para todos os lados a partir de uma posição
    static Light point(Vec3 pos, Vec3 color, double a, double b, double c) {
        Light l; l.type = LIGHT_POINT; l.pos = pos; l.color = color; l.a = a; l.b = b; l.c = c; return l;
    }
    // LIGHT_SPOT: como a pontual, mas só dentro de um cone apontado para 'target'
    static Light spot(Vec3 pos, Vec3 target, Vec3 color, double innerDeg, double outerDeg,
                      double a, double b, double c) {
        Light l; l.type = LIGHT_SPOT; l.pos = pos; l.dir = normalize(target - pos); l.color = color;
        l.a = a; l.b = b; l.c = c;
        l.innerCos = std::cos(innerDeg * PI / 180); l.outerCos = std::cos(outerDeg * PI / 180);
        return l;
    }
    // DIRECIONAL: raios paralelos, como a luz da lua (sem posição, sem atenuação)
    static Light directional(Vec3 dirFromLight, Vec3 color) {
        Light l; l.type = LIGHT_DIRECTIONAL; l.dir = normalize(dirFromLight); l.color = color; return l;
    }
};

struct Scene {
    std::vector<std::unique_ptr<Object>> objects;
    std::vector<Light> lights;
    Vec3 ambient{0.25, 0.25, 0.30};
    Vec3 background{0.03, 0.03, 0.08};

    template <class T> T* add(T* o) { objects.emplace_back(o); return o; }

    // BVH DA CENA: a mesma ideia da BVH das malhas, só que com os OBJETOS. Em vez de testar
    // as ~50 caixas da cena em todo raio, o raio desce numa árvore de caixas e só chega aos
    // objetos que estão no caminho dele. Objetos sem caixa ficam numa lista à parte.
    struct SNode { Vec3 lo, hi; int left = -1, right = -1, start = 0, count = 0; };
    std::vector<SNode> nodes;
    std::vector<const Object*> ordem;        // objetos com caixa, na ordem das folhas
    std::vector<const Object*> semCaixa;     // objetos sem caixa (testados sempre)

    int buildNode(int start, int end) {
        SNode n;
        n.lo = Vec3(INF, INF, INF); n.hi = Vec3(-INF, -INF, -INF);
        Vec3 clo = n.lo, chi = n.hi;
        for (int i = start; i < end; i++) {
            const Object* o = ordem[i];
            n.lo = Vec3(minOf(n.lo.x, o->wlo.x), minOf(n.lo.y, o->wlo.y), minOf(n.lo.z, o->wlo.z));
            n.hi = Vec3(maxOf(n.hi.x, o->whi.x), maxOf(n.hi.y, o->whi.y), maxOf(n.hi.z, o->whi.z));
            Vec3 c = (o->wlo + o->whi) * 0.5;
            clo = Vec3(minOf(clo.x, c.x), minOf(clo.y, c.y), minOf(clo.z, c.z));
            chi = Vec3(maxOf(chi.x, c.x), maxOf(chi.y, c.y), maxOf(chi.z, c.z));
        }
        int id = (int)nodes.size();
        nodes.push_back(n);
        if (end - start <= 2) { nodes[id].start = start; nodes[id].count = end - start; return id; }
        Vec3 ext = chi - clo;
        int axis = (ext.x > ext.y && ext.x > ext.z) ? 0 : (ext.y > ext.z ? 1 : 2);
        int mid = (start + end) / 2;
        std::nth_element(ordem.begin() + start, ordem.begin() + mid, ordem.begin() + end,
                         [axis](const Object* a, const Object* b) {
                             Vec3 ca = a->wlo + a->whi, cb = b->wlo + b->whi;
                             return (axis == 0 ? ca.x : axis == 1 ? ca.y : ca.z) < (axis == 0 ? cb.x : axis == 1 ? cb.y : cb.z);
                         });
        int l = buildNode(start, mid);
        int r = buildNode(mid, end);
        nodes[id].left = l; nodes[id].right = r;
        return id;
    }

    // Calcula a caixa (no mundo) de todos os objetos e monta a BVH da cena.
    // Chamar depois de montar a cena e sempre que um objeto mudar de lugar.
    void updateBoxes() {
        ordem.clear(); semCaixa.clear(); nodes.clear();
        for (auto& o : objects) {
            o->updateBox();
            if (o->hasBox) ordem.push_back(o.get()); else semCaixa.push_back(o.get());
        }
        if (!ordem.empty()) buildNode(0, (int)ordem.size());
    }
};

// Raio x caixa usando 1/direção já calculado; aceita só t entre 0 e tMax
static bool slabHit(const Vec3& lo, const Vec3& hi, const Ray& r, const double inv[3], double tMax) {
    double t0 = 0, t1 = tMax;
    const double o[3] = {r.origin.x, r.origin.y, r.origin.z};
    const double l[3] = {lo.x - EPS, lo.y - EPS, lo.z - EPS}, h[3] = {hi.x + EPS, hi.y + EPS, hi.z + EPS};
    for (int i = 0; i < 3; i++) {
        double ta = (l[i] - o[i]) * inv[i], tb = (h[i] - o[i]) * inv[i];
        if (ta > tb) { double tmp = ta; ta = tb; tb = tmp; }
        if (ta > t0) t0 = ta;
        if (tb < t1) t1 = tb;
        if (t0 > t1) return false;
    }
    return true;
}

// 1/direção do raio (com proteção para componente zero), calculado uma vez por raio
static void invDir(const Ray& r, double inv[3]) {
    const double d[3] = {r.dir.x, r.dir.y, r.dir.z};
    for (int i = 0; i < 3; i++) {
        double v = d[i];
        if (std::fabs(v) < 1e-12) v = (v < 0) ? -1e-12 : 1e-12;
        inv[i] = 1.0 / v;
    }
}

bool closestHit(const Scene& s, const Ray& r, Hit& best) {
    bool found = false;
    double inv[3];
    invDir(r, inv);
    if (s.ordem.size() + s.semCaixa.size() != s.objects.size()) {   // BVH desatualizada: testa tudo
        for (const auto& o : s.objects) {
            Hit h;
            if (o->intersect(r, h) && h.t < best.t) { best = h; found = true; }
        }
        return found;
    }
    for (const Object* o : s.semCaixa) {
        Hit h;
        if (o->intersectAfterBox(r, h) && h.t < best.t) { best = h; found = true; }
    }
    if (s.nodes.empty()) return found;
    int stack[64], sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const Scene::SNode& n = s.nodes[stack[--sp]];
        if (!slabHit(n.lo, n.hi, r, inv, best.t)) continue;   // caixa errada ou mais longe que o melhor
        if (n.count > 0) {
            for (int i = n.start; i < n.start + n.count; i++) {
                const Object* o = s.ordem[i];
                if (!o->boxHitFast(r, inv, best.t)) continue;
                Hit h;
                if (o->intersectAfterBox(r, h) && h.t < best.t) { best = h; found = true; }
            }
        } else {
            stack[sp++] = n.left;
            stack[sp++] = n.right;
        }
    }
    return found;
}

// Um objeto bloqueia esta luz? (faz sombra e não está na lista semSombra da luz)
static bool blocks(const Object* o, const Ray& toLight, double distToLight, const Light& light) {
    if (!o->castsShadow) return false;
    if (std::find(light.semSombra.begin(), light.semSombra.end(), o) != light.semSombra.end()) return false;
    Hit h;
    return o->intersectAfterBox(toLight, h) && h.t < distToLight;
}

bool inShadow(const Scene& s, const Ray& toLight, double distToLight, const Light& light) {
    double inv[3];
    invDir(toLight, inv);
    if (s.ordem.size() + s.semCaixa.size() != s.objects.size()) {   // BVH desatualizada: testa tudo
        for (const auto& o : s.objects) {
            if (!o->boxHitFast(toLight, inv, distToLight)) continue;
            if (blocks(o.get(), toLight, distToLight, light)) return true;
        }
        return false;
    }
    for (const Object* o : s.semCaixa)
        if (blocks(o, toLight, distToLight, light)) return true;
    if (s.nodes.empty()) return false;
    int stack[64], sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const Scene::SNode& n = s.nodes[stack[--sp]];
        if (!slabHit(n.lo, n.hi, toLight, inv, distToLight)) continue;
        if (n.count > 0) {
            for (int i = n.start; i < n.start + n.count; i++) {
                const Object* o = s.ordem[i];
                if (!o->castsShadow || !o->boxHitFast(toLight, inv, distToLight)) continue;
                if (blocks(o, toLight, distToLight, light)) return true;
            }
        } else {
            stack[sp++] = n.left;
            stack[sp++] = n.right;
        }
    }
    return false;
}

static bool gDestaque = true;          // destaque amarelo do objeto selecionado (caixa na aba Material)
const Object* gSelected = nullptr;     // objeto escolhido pelo PICK (aparece com um brilho amarelo)

Vec3 shade(const Scene& s, const Ray& ray, const Hit& hit) {
    const Material& m = hit.obj->mat;
    Vec3 N = hit.normal;
    if (dot(N, ray.dir) > 0) N = -N;
    Vec3 V = -ray.dir;

    // Se o material tem textura, a cor do ponto vem da imagem
    Vec3 kd = m.kd, ka = m.ka;
    if (m.tex && hit.hasUV) {
        Vec3 c = m.tex->sample(hit.u, hit.v);
        kd = c; ka = c * 0.4;
    }

    Vec3 color = m.ke + ka * s.ambient;

    for (const Light& light : s.lights) {
        if (!light.enabled) continue;
        Vec3 L;                       // direção do ponto até a luz
        double dist, att = 1.0, spot = 1.0;

        if (light.type == Light::LIGHT_DIRECTIONAL) {
            L = -light.dir;           // todos os raios têm a mesma direção
            dist = INF;               // a luz está "infinitamente longe"
        } else {
            Vec3 toLight = light.pos - hit.point;
            dist = length(toLight);
            L = toLight * (1.0 / dist);
            att = 1.0 / (light.a + light.b * dist + light.c * dist * dist);

            if (light.type == Light::LIGHT_SPOT) {
                // ângulo entre o eixo do spot e a direção luz -> ponto
                double cosAng = dot(-L, light.dir);
                if (cosAng <= light.outerCos) continue;       // fora do cone: sem luz
                double t = (cosAng - light.outerCos) / (light.innerCos - light.outerCos);
                if (t > 1) t = 1;
                spot = t * t * (3 - 2 * t);                   // borda suave (smoothstep)
            }
        }

        double nl = dot(N, L);
        if (nl <= 0) continue;

        Ray shadowRay{hit.point + N * EPS, L};
        if (inShadow(s, shadowRay, dist, light)) continue;

        att *= spot;
        Vec3 diffuse = kd * nl;
        Vec3 R = reflect(-L, N);
        double rv = dot(R, V);
        Vec3 specular = (rv > 0) ? m.ks * std::pow(rv, m.shininess) : Vec3(0, 0, 0);
        color += (diffuse + specular) * light.color * att;
    }
    if (hit.obj == gSelected) color = color * 0.7 + Vec3(0.30, 0.28, 0.0);   // destaque
    return color;
}

// ------------------------------------------------------------
// REFLEXÃO (o mar funciona como um espelho meio escuro)
//   Se o objeto atingido tem kr > 0, lança um RAIO REFLETIDO a partir do ponto
//   e mistura a cor do que ele acerta:  cor = (1 - kr) * Phong  +  kr * cor_refletida.
//   'depth' limita quantas vezes o raio pode quicar (aqui basta 1 ou 2).
//   A superfície da água ganha ondinhas: a normal é levemente "balançada" por senos.
// ------------------------------------------------------------
Vec3 waterNormal(const Vec3& p, const Vec3& n) {
    double dx = 0.018 * std::cos(p.x * 7.0 + p.z * 2.0) + 0.010 * std::cos(p.x * 13.0 - p.z * 5.0);
    double dz = 0.018 * std::cos(p.z * 9.0 - p.x * 1.5) + 0.010 * std::cos(p.z * 17.0 + p.x * 4.0);
    return normalize(n + Vec3(dx, 0, dz));
}

Vec3 trace(const Scene& s, const Ray& ray, int depth) {
    Hit hit;
    if (!closestHit(s, ray, hit)) return s.background;
    const Material& m = hit.obj->mat;
    if (m.kr > 0) hit.normal = waterNormal(hit.point, hit.normal);
    Vec3 color = shade(s, ray, hit);
    if (m.kr > 0 && depth > 0) {
        Vec3 N = hit.normal;
        if (dot(N, ray.dir) > 0) N = -N;
        Ray refl{hit.point + N * EPS, normalize(reflect(ray.dir, N))};
        color = color * (1 - m.kr) + trace(s, refl, depth - 1) * m.kr;
    }
    return color;
}

// ------------------------------------------------------------
// 8) Confere o 1º octante (com as transformações já aplicadas)
//    Obs.: a caixa é "conservadora" (um pouco maior que o objeto
//    real quando há rotação), então um aviso pode ser exagero.
// ------------------------------------------------------------
void checkFirstOctant(const Scene& s) {
    bool ok = true;
    for (const auto& o : s.objects) {
        Vec3 lo, hi;
        if (!o->bounds(lo, hi)) continue;
        if (lo.x <= 0 || lo.y <= 0 || lo.z <= 0) {
            std::printf("AVISO: '%s' pode sair do 1o octante (min = %.2f, %.2f, %.2f)\n",
                        o->name.c_str(), lo.x, lo.y, lo.z);
            ok = false;
        }
    }
    if (ok) std::printf("OK: todos os objetos estao no 1o octante.\n");
}

void saveBMP(const char* name, const std::vector<Vec3>& img, int W, int H) {
    int rowSize = (3 * W + 3) & ~3;
    uint32_t fileSize = 54 + rowSize * H;
    uint8_t hdr[54] = {'B', 'M'};
    auto put32 = [&](int pos, uint32_t v) { for (int k = 0; k < 4; k++) hdr[pos + k] = (v >> (8 * k)) & 255; };
    put32(2, fileSize); put32(10, 54); put32(14, 40);
    put32(18, W); put32(22, H);
    hdr[26] = 1; hdr[28] = 24;
    put32(34, rowSize * H);

    std::ofstream f(name, std::ios::binary);
    f.write((char*)hdr, 54);
    std::vector<uint8_t> row(rowSize, 0);
    auto toByte = [](double v) {
        if (v < 0.0) v = 0.0;
        if (v > 1.0) v = 1.0;
        return (uint8_t)(v * 255.0 + 0.5);
    };
    for (int j = H - 1; j >= 0; j--) {
        for (int i = 0; i < W; i++) {
            const Vec3& c = img[j * W + i];
            row[3 * i + 0] = toByte(c.z);
            row[3 * i + 1] = toByte(c.y);
            row[3 * i + 2] = toByte(c.x);
        }
        f.write((char*)row.data(), rowSize);
    }
}


// ============================================================
//  PARTE 2: CENA, PICK e INTERFACE GRAFICA (API do Windows)
// ============================================================
#include <commctrl.h>

// ---- Texturas (globais, para existirem enquanto o programa roda) ----
static Texture texAreia, texListras, texBola, texRocha;
static bool okAreia = false, okListras = false, okEstrela = false, okBola = false, okRocha = false;

// ------------------------------------------------------------
// Monta a cena (a mesma de projecoes.cpp)
// ------------------------------------------------------------
static void buildScene(Scene& scene) {
    // ---- Texturas (arquivos .bmp na mesma pasta do executável) ----

    // ---- Materiais ----
    Material areia   {{0.30, 0.27, 0.20}, {0.76, 0.70, 0.50}, {0.05, 0.05, 0.05}, 4}; areia.nome = "Areia";
    Material torre   {{0.35, 0.35, 0.35}, {0.90, 0.90, 0.88}, {0.30, 0.30, 0.30}, 20}; torre.nome = "Torre Listrada";
    Material telhado {{0.30, 0.05, 0.05}, {0.75, 0.12, 0.10}, {0.50, 0.50, 0.50}, 40}; telhado.nome = "Telhado";
    Material lampada {{0.00, 0.00, 0.00}, {0.10, 0.10, 0.05}, {0.00, 0.00, 0.00}, 1, {1.0, 0.90, 0.45}}; lampada.nome = "Lampada";
    Material boia    {{0.30, 0.05, 0.05}, {0.90, 0.40, 0.10}, {0.90, 0.90, 0.90}, 60}; boia.nome = "Boia Laranja";
    Material madeira {{0.18, 0.10, 0.05}, {0.45, 0.28, 0.14}, {0.10, 0.10, 0.10}, 8}; madeira.nome = "Madeira";
    Material pedra   {{0.20, 0.20, 0.22}, {0.50, 0.50, 0.55}, {0.15, 0.15, 0.15}, 12}; pedra.nome = "Pedra Cinza";
    Material tecido  {{0.35, 0.28, 0.02}, {0.95, 0.75, 0.10}, {0.05, 0.05, 0.05}, 3}; tecido.nome = "Tecido";
    if (okAreia)   areia.tex = &texAreia;
    if (okListras) torre.tex = &texListras;


    // ESCALA DA CENA: 1 unidade ~ 2 metros. Os tamanhos foram escolhidos para ficarem
    //   coerentes entre si: farol ~12 m, posto de salva-vidas ~6 m (plataforma a ~2,5 m),
    //   lampião ~3,5 m, botes ~4,4 m, bola de praia ~70 cm, estrela-do-mar ~70 cm.

    // chão (plano finito com textura de areia)
    scene.add(new Plane("chao", {0, 0.5, 0}, {0, 1, 0}, {0.5, 0.4, 0.5}, {9.5, 0.6, 7.8}, areia));

    // MAR: plano um pouco abaixo da areia, na frente da praia (z de 7.8 a 9.5).
    //   Ele passa também por baixo da areia, para não sobrar fresta entre os dois.
    //   kr = 0.55 -> reflete o farol, o lampião, o barco e o brilho das luzes.
    Material agua {{0.02, 0.05, 0.10}, {0.05, 0.16, 0.28}, {0.90, 0.90, 0.90}, 120}; agua.nome = "Agua";
    agua.kr = 0.60;
    scene.add(new Plane("mar", {0, 0.44, 0}, {0, 1, 0}, {0.5, 0.34, 0.5}, {9.5, 0.54, 9.5}, agua));

    // farol: cilindro (com listras) + varanda + lâmpada (esfera) + telhado (cone)
    scene.add(new Cylinder("torre", {7, 0.5, 3.5}, {0, 1, 0}, 4.0, 0.7, torre));
    Cylinder* varanda = scene.add(new Cylinder("varanda", {7, 4.5, 3.5}, {0, 1, 0}, 0.2, 1.0, telhado));
    varanda->castsShadow = false;          // senão a varanda tapa quase toda a luz do farol
    Sphere* lampadaFarol = scene.add(new Sphere("lampada", {7, 5.0, 3.5}, 0.45, lampada));
    lampadaFarol->castsShadow = false;     // a luz pontual fica dentro dela
    scene.add(new Cone("telhado_farol", {7, 5.4, 3.5}, {0, 1, 0}, 1.1, 0.9, telhado));

    // POSTO DE SALVA-VIDAS - todas as peças são modeladas em volta da ORIGEM (chão em y = 0,
    //   frente virada para o mar, +z) e depois recebem as MESMAS transformações:
    //   1) rotação de 15° em torno do eixo Y   2) TRANSLAÇÃO até o lugar final na areia
    Material vermelhoSV {{0.30, 0.05, 0.04}, {0.85, 0.12, 0.10}, {0.35, 0.35, 0.35}, 25}; vermelhoSV.nome = "Vermelho Posto";
    Material amareloSV  {{0.32, 0.26, 0.04}, {0.95, 0.78, 0.12}, {0.30, 0.30, 0.30}, 20}; amareloSV.nome = "Amarelo Posto";
    Material brancoSV   {{0.30, 0.30, 0.30}, {0.92, 0.92, 0.90}, {0.20, 0.20, 0.20}, 15}; brancoSV.nome = "Branco Posto";
    Material vidro      {{0.02, 0.03, 0.06}, {0.06, 0.10, 0.18}, {0.90, 0.90, 0.90}, 90}; vidro.nome = "Vidro";
    Mat4 giraPosto = rotationY(15), levaPosto = translation({3.1, 0.5, 6.0});
    std::vector<Object*> posto;                                    // peças que recebem as transformações

    // pernas: 4 cilindros brancos
    const double px[2] = {-0.5, 0.5}, pz[2] = {-0.45, 0.45};
    for (int i = 0; i < 2; i++)
        for (int k = 0; k < 2; k++)
            posto.push_back(scene.add(new Cylinder("posto_perna", {px[i], 0, pz[k]}, {0, 1, 0}, 1.25, 0.06, brancoSV)));
    // plataforma de madeira (passa um pouco da cabine na frente: é o "deck" de onde se vigia o mar)
    Mesh* deck = scene.add(new Mesh("posto_plataforma", madeira));
    addBox(*deck, {-0.75, 1.2, -0.65}, {0.75, 1.3, 0.85});
    posto.push_back(deck);
    // cabine vermelha
    Mesh* cabine = scene.add(new Mesh("posto_salva_vidas", vermelhoSV));
    addBox(*cabine, {-0.6, 1.3, -0.55}, {0.6, 2.3, 0.4});              // 1.0 de altura (~2 m)
    posto.push_back(cabine);
    // janela virada para o mar (vidro escuro e brilhante, colado na frente da cabine)
    Mesh* janela = scene.add(new Mesh("posto_janela", vidro));
    janela->addQuad({-0.42, 1.72, 0.405}, {0.42, 1.72, 0.405}, {0.42, 2.12, 0.405}, {-0.42, 2.12, 0.405});
    posto.push_back(janela);
    // telhado amarelo (pirâmide)
    Mesh* telhadoSV = scene.add(new Mesh("posto_telhado", amareloSV));
    addPyramid(*telhadoSV, {-0.78, 2.3, -0.72}, {0.78, 2.3, 0.58}, 0.45);
    posto.push_back(telhadoSV);
    // escada branca na frente da plataforma (virada para o mar): 2 corrimãos inclinados + degraus,
    //   tudo com CILINDROS de eixo qualquer (do pé da escada, na areia, até acima da plataforma)
    Vec3 pe(0.0, 0.0, 1.55), topo(0.0, 1.50, 0.83);
    Vec3 eixoEscada = topo - pe;
    double compEscada = length(eixoEscada);
    for (int k = -1; k <= 1; k += 2)                                 // corrimão em x = -0.22 e x = +0.22
        posto.push_back(scene.add(new Cylinder("posto_escada", pe + Vec3(0.22 * k, 0, 0),
                                               eixoEscada, compEscada, 0.03, brancoSV)));
    for (int d = 1; d <= 5; d++) {                                   // 5 degraus (cilindros deitados em x)
        Vec3 p = pe + eixoEscada * (0.15 * d);
        posto.push_back(scene.add(new Cylinder("posto_escada", p + Vec3(-0.22, 0, 0), {1, 0, 0}, 0.44, 0.022, brancoSV)));
    }
    // mastro com bandeirinha vermelha e amarela (dividida na diagonal) no alto do telhado
    posto.push_back(scene.add(new Cylinder("posto_mastro", {0, 2.7, -0.07}, {0, 1, 0}, 0.65, 0.025, brancoSV)));
    Mesh* bandV = scene.add(new Mesh("posto_bandeira", vermelhoSV));
    bandV->addTriangle({0.03, 3.1, -0.07}, {0.45, 3.1, -0.07}, {0.03, 3.33, -0.07});
    Mesh* bandA = scene.add(new Mesh("posto_bandeira", amareloSV));
    bandA->addTriangle({0.45, 3.1, -0.07}, {0.45, 3.33, -0.07}, {0.03, 3.33, -0.07});
    posto.push_back(bandV); posto.push_back(bandA);

    for (Object* o : posto) { o->apply(giraPosto); o->apply(levaPosto); }

    // BARCO (modelo WoodenBoat.obj) - lido de arquivo, depois: rotação de 90° em Y (o modelo vem
    //   deitado em Z) e translação até o mar, boiando reto
    Mesh* barco = scene.add(new Mesh("barco", madeira));
    int nBarco = loadOBJ(*barco, findAsset("WoodenBoat.obj").c_str(), 2.2);   // comprimento 2.2 (~4,4 m, um bote a remo)
    if (nBarco > 0) {
        barco->apply(rotationY(90));                        // proa (+Z no arquivo) passa a apontar para +X
        barco->apply(translation({2.4, 0.43, 8.65}));     // quilha 1 cm dentro d'água (mar em y = 0.44)

        // SEGUNDO BARCO = cópia do primeiro ESPELHADA em relação a um PLANO ARBITRÁRIO
        //   (passa por (4.5, 0.4, 8.65), normal (1, 0, -0.06) -> não é paralelo a nenhum plano dos eixos).
        //   O espelho inverte o barco: a proa (pontuda) aponta para o outro lado e a popa
        //   (reta) troca de lado, coisa que nenhuma translação faria.
        //   A inclinação da normal é pequena porque o espelho também desloca o barco em z
        //   (2 x distância até o plano x componente z da normal) e a faixa de mar é estreita.
        Mesh* barco2 = scene.add(new Mesh(*barco));      // copia malha + transformações já aplicadas
        barco2->name = "barco_espelhado";
        barco2->apply(mirrorPlane({4.5, 0.4, 8.65}, {1, 0, -0.06}));
    }

    // BOLA DE PRAIA (modelo beach_ball.obj, com TEXTURA e normais suaves) no lugar da boia.
    //   loadOBJ deixa a bola com 0.35 de diâmetro (~70 cm), apoiada em y = 0; ela é girada em torno
    //   do próprio centro (para os gomos aparecerem inclinados) e levada à areia.
    Material plasticoBola {{0.30, 0.30, 0.30}, {0.90, 0.90, 0.90}, {0.60, 0.60, 0.60}, 50}; plasticoBola.nome = "Plastico da bola";
    if (okBola) plasticoBola.tex = &texBola;
    Mesh* bola = scene.add(new Mesh("bola_de_praia", plasticoBola));
    const double diamBola = 0.35;
    if (loadOBJ(*bola, findAsset("beach_ball.obj").c_str(), diamBola) > 0) {
        // rotação em torno de um EIXO ARBITRÁRIO (1, 0.3, 0.2) com QUATÉRNIO, pelo centro da bola:
        //   os gomos ficam inclinados, como se ela tivesse acabado de rolar
        Quat q = Quat::fromAxisAngle({1.0, 0.3, 0.2}, 40);
        bola->apply(around(q.toMatrix(), {0, diamBola / 2, 0}));
        bola->apply(translation({5.6, 0.5, 6.5}));
    } else {
        // sem o arquivo: volta a ser a boia (esfera)
        scene.objects.pop_back();
        scene.add(new Sphere("boia", {5.6, 0.5 + diamBola / 2, 6.5}, diamBola / 2, boia));
    }

    // PEDRA (modelo Rock_1.OBJ, com TEXTURA Rock_1.bmp e normais suaves).
    //   O arquivo vem com o eixo Z para cima, então ele é deitado de volta com uma rotação
    //   em X; depois recebe uma ESCALA não uniforme leve (um pouco mais larga em x),
    //   um giro em Y e a translação até a areia.
    Material pedraTex = pedra; pedraTex.nome = "Pedra com textura";
    if (okRocha) pedraTex.tex = &texRocha;
    Mesh* rocha = scene.add(new Mesh("pedra", pedraTex));
    if (loadOBJ(*rocha, findAsset("Rock_1.OBJ").c_str(), 1.8) > 0) {
        Vec3 lo = rocha->lo, hi = rocha->hi;                         // caixa do modelo já normalizado
        rocha->apply(rotationX(-90));                                // Z do arquivo vira o "cima" (y)
        rocha->apply(translation({0, -lo.z, (lo.y + hi.y) / 2}));    // apoia em y = 0 e centraliza em z
        rocha->apply(scaling({1.1, 1.0, 0.95}));                     // ESCALA não uniforme (leve, para não deformar)
        rocha->apply(rotationY(25));
        rocha->apply(translation({8.5, 0.5, 5.0}));
    } else {
        // sem o arquivo: volta a ser a pedra antiga (esfera ESCALADA e girada em Z)
        scene.objects.pop_back();
        Vec3 cp(8.5, 0.75, 5.0);
        Sphere* r = scene.add(new Sphere("pedra", cp, 0.8, pedra));
        r->apply(around(scaling({1.1, 0.5, 1.0}), cp));
        r->apply(around(rotationZ(20), cp));
    }

    // MASTRO + BANDEIRA: a bandeira recebe CISALHAMENTO; depois os dois são inclinados juntos (rotação em X)
    Cylinder* mastro = scene.add(new Cylinder("mastro", {5.0, 0.5, 2.6}, {0, 1, 0}, 3.2, 0.05, madeira));
    Mesh* bandeira = scene.add(new Mesh("bandeira", tecido));
    bandeira->addQuad({4.95, 2.7, 2.6}, {3.85, 2.7, 2.6}, {3.85, 3.4, 2.6}, {4.95, 3.4, 2.6});   // tremula para -x (longe da sombra do farol)
    // Cisalhamento ancorado no mastro (x = 4.95): quanto mais longe do mastro (dx < 0), mais a bandeira
    //   cai (y' = y + 0.30*dx)  e vai para trás (z' = z + 0.35*dx).  A borda do mastro fica parada.
    bandeira->apply(around(shearing(0, 0, 0.30, 0, 0.35, 0), {4.95, 0, 2.6}));
    Mat4 inclina = around(rotationX(-6), {5.0, 0.5, 2.6});
    mastro->apply(inclina);
    bandeira->apply(inclina);

    // LAMPIÃO: poste (cilindro) + lâmpada (esfera que emite luz e não projeta sombra)
    Cylinder* poste = scene.add(new Cylinder("poste_lampiao", {6.0, 0.5, 7.0}, {0, 1, 0}, 1.6, 0.05, madeira));
    // (o poste faz sombra da lua e do farol; só não bloqueia a luz do próprio lampião, ver LUZES)
    Sphere* lampiao = scene.add(new Sphere("lampiao", {6.0, 2.25, 7.0}, 0.16, lampada));
    lampiao->castsShadow = false;
    // chapéu do lampião (cone): a luz só sai para baixo, por isso ele é um SPOT
    scene.add(new Cone("chapeu_lampiao", {6.0, 2.36, 7.0}, {0, 1, 0}, 0.16, 0.26, telhado));

    // MODELO .OBJ: estrela-do-mar lida de arquivo (estrela.obj, na pasta do executável).
    //   loadOBJ deixa o modelo com 0.35 de largura (~70 cm), centrado na origem e apoiado em y = 0;
    //   depois ele é girado e levado ao lugar com as mesmas transformações das outras malhas.
    Material coral {{0.30, 0.12, 0.08}, {0.95, 0.45, 0.30}, {0.25, 0.25, 0.25}, 10}; coral.nome = "Coral";
    Mesh* estrela = scene.add(new Mesh("estrela_do_mar", coral));
    int nTri = loadOBJ(*estrela, findAsset("estrela.obj").c_str(), 0.35);
    if (nTri > 0) {
        estrela->apply(rotationY(20));
        estrela->apply(translation({8.6, 0.5, 6.4}));
        okEstrela = true;
    } else {
        okEstrela = false;
    }

    // LUA: esfera que brilha sozinha (emissão), no céu ATRÁS DA CÂMERA (ainda no 1º octante).
    //   Ela fica na direção (0.45, 0.65, 0.62) a partir do centro da cena, a 22 unidades,
    //   e a luz DIRECIONAL abaixo é calculada a partir da posição dela: as sombras e os
    //   brilhos vêm da lua. Ela não aparece nas vistas prontas; para vê-la, vire a câmera
    //   na interface (ex.: Eye = (5, 3, 4) e At = (13, 12, 16)).
    Vec3 centroCena(5.0, 0.5, 5.0);
    Vec3 posLua = centroCena + normalize(Vec3(0.45, 0.65, 0.62)) * 22.0;
    Material luaMat {{0, 0, 0}, {0.05, 0.05, 0.05}, {0, 0, 0}, 1, {0.92, 0.93, 0.85}}; luaMat.nome = "Lua";
    Sphere* lua = scene.add(new Sphere("lua", posLua, 1.2, luaMat));
    lua->castsShadow = false;      // senão ela taparia a própria luz

    // ---------------- LUZES ----------------
    scene.ambient = Vec3(0.14, 0.15, 0.24);                                // AMBIENTE (noite azulada)
    // DIRECIONAL = luz da lua: a direção vai da LUA até o centro da cena
    scene.lights.push_back(Light::directional(centroCena - posLua, {0.50, 0.55, 0.80}));
    // PONTUAL = a lâmpada do farol (brilha para todos os lados)
    scene.lights.push_back(Light::point({7.0, 5.0, 3.5}, {1.6, 1.3, 0.75}, 1.0, 0.0, 0.02));
    // SPOT = o lampião, com chapéu, apontado reto para baixo (cone de luz no chão)
    scene.lights.push_back(Light::spot({6.0, 2.25, 7.0}, {6.0, 0.5, 7.0}, {1.6, 1.05, 0.50},
                                       30, 50, 1.0, 0.0, 0.15));
    scene.lights.back().semSombra.push_back(poste);   // a lâmpada fica logo acima do poste: ele não tapa a própria luz


    scene.updateBoxes();
}

// ============================================================
// RELATORIO "REQUISITOS": numeros tirados da cena de verdade (nada escrito a mao).
//  Responde o que o professor pode pedir e que antes so dava para ver abrindo o codigo:
//  quantos materiais distintos, que tipos de objeto, quais luzes, texturas, malhas,
//  espelhamento, primeiro octante, camera... Tudo e CONTADO agora, em cima da cena.
// ============================================================
static std::string fmt(const char* f, ...) {
    char b[600];
    va_list a; va_start(a, f); std::vsnprintf(b, sizeof(b), f, a); va_end(a);
    return b;
}

static const char* tipoDe(const Object* o) {
    if (dynamic_cast<const Sphere*>(o))   return "Esfera";
    if (dynamic_cast<const Plane*>(o))    return "Plano";
    if (dynamic_cast<const Cylinder*>(o)) return "Cilindro";
    if (dynamic_cast<const Cone*>(o))     return "Cone";
    if (dynamic_cast<const Mesh*>(o))     return "Malha";
    return "?";
}

static const char* nomeTextura(const Texture* t) {
    if (!t) return "-";
    if (t == &texAreia)   return "areia.bmp";
    if (t == &texListras) return "listras.bmp";
    if (t == &texBola)    return "beach_ball.bmp";
    if (t == &texRocha)   return "Rock_1.bmp";
    return "?";
}

static bool vIgual(const Vec3& a, const Vec3& b) {
    return std::fabs(a.x - b.x) < 1e-9 && std::fabs(a.y - b.y) < 1e-9 && std::fabs(a.z - b.z) < 1e-9;
}
// Dois materiais sao o MESMO se todos os coeficientes (e a textura) forem iguais.
static bool mesmoMat(const Material& a, const Material& b) {
    return vIgual(a.ka, b.ka) && vIgual(a.kd, b.kd) && vIgual(a.ks, b.ks) && vIgual(a.ke, b.ke) &&
           std::fabs(a.shininess - b.shininess) < 1e-9 && std::fabs(a.kr - b.kr) < 1e-9 && a.tex == b.tex;
}

struct GrupoMat { Material m; std::vector<const Object*> usos; };

// Junta os objetos que usam o mesmo material: o tamanho da lista = quantos materiais DISTINTOS existem.
static std::vector<GrupoMat> agruparMateriais(const Scene& s) {
    std::vector<GrupoMat> g;
    for (const auto& up : s.objects) {
        const Object* o = up.get();
        bool achou = false;
        for (auto& x : g) if (mesmoMat(x.m, o->mat)) { x.usos.push_back(o); achou = true; break; }
        if (!achou) { GrupoMat n; n.m = o->mat; n.usos.push_back(o); g.push_back(n); }
    }
    return g;
}

static double det3(const Mat4& M) {          // determinante da parte 3x3: NEGATIVO = a matriz espelha
    return M.m[0][0] * (M.m[1][1] * M.m[2][2] - M.m[1][2] * M.m[2][1])
         - M.m[0][1] * (M.m[1][0] * M.m[2][2] - M.m[1][2] * M.m[2][0])
         + M.m[0][2] * (M.m[1][0] * M.m[2][1] - M.m[1][1] * M.m[2][0]);
}



// ------------------------------------------------------------
// INFO DO OBJETO (quadro no alto da coluna do meio): so o que importa para o professor.
// Sem objeto selecionado, mostra quantos materiais distintos a cena tem.
// ------------------------------------------------------------
static std::string v3c(const Vec3& a) { return fmt("(%.2f, %.2f, %.2f)", a.x, a.y, a.z); }

static std::string infoCena(const Scene& s) {
    std::vector<GrupoMat> gm = agruparMateriais(s);
    std::vector<const Texture*> texs;
    for (const auto& up : s.objects)
        if (up->mat.tex && std::find(texs.begin(), texs.end(), up->mat.tex) == texs.end()) texs.push_back(up->mat.tex);
    return fmt("PICK: clique em um objeto na imagem\nCena: %d objetos, %d materiais distintos,\n%d texturas.",
               (int)s.objects.size(), (int)gm.size(), (int)texs.size());
}

static std::string infoObjeto(const Object* o, const Scene& s) {
    const Material& m = o->mat;
    std::string r = fmt("Selecionado: %s (%s)\n", o->name.c_str(), tipoDe(o));
    Vec3 lo, hi;
    if (o->bounds(lo, hi)) {
        bool in = lo.x > 0 && lo.y > 0 && lo.z > 0;
        r += fmt("Centro: %s   1o octante: %s\n", v3c((lo + hi) * 0.5).c_str(), in ? "OK" : "FORA!");
    }
    r += fmt("Material: %s, brilho n=%g\n", m.nome.empty() ? "sem nome" : m.nome.c_str(), m.shininess);
    r += fmt("kd %s  ks %s\n", v3c(m.kd).c_str(), v3c(m.ks).c_str());
    std::string extra;
    extra += m.tex ? std::string("Textura: ") + nomeTextura(m.tex) : std::string("Sem textura");
    if (m.kr > 0) extra += fmt(" | reflexao kr=%.2f", m.kr);
    if (det3(o->M) < 0) extra += " | ESPELHADO";
    return r + extra;
}

// ------------------------------------------------------------
// Cameras prontas (mesmos valores de projecoes.cpp)
// ------------------------------------------------------------
static const char* presetNames[8] = {
    "Perspectiva", "Zoom out", "Zoom in", "1 ponto de fuga",
    "2 pontos de fuga", "3 pontos de fuga", "Ortografica", "Obliqua"};

static Camera makePreset(int id) {
    // 1) Perspectiva "normal"
    Camera persp;

    // 2) ZOOM OUT: janela MAIOR -> campo de visão maior -> a cena parece mais longe
    Camera zoomOut = persp;
    zoomOut.xmin = -4.4; zoomOut.xmax = 4.4; zoomOut.ymin = -4.4; zoomOut.ymax = 4.4;

    // 3) ZOOM IN: janela MENOR (e deslocada para o farol) -> campo de visão menor -> cena "mais perto"
    Camera zoomIn = persp;
    zoomIn.xmin = -0.3; zoomIn.xmax = 1.9; zoomIn.ymin = -0.5; zoomIn.ymax = 1.7;

    // 4) UM ponto de fuga: câmera olhando EXATAMENTE ao longo do eixo z (at tem o mesmo x e y do eye).
    //    As linhas paralelas a z convergem; as de x e de y continuam paralelas.
    Camera vp1;
    vp1.eye = {5, 3.5, 16}; vp1.at = {5, 3.5, 4};
    // janela ASSIMÉTRICA: desce a janela (ymin/ymax) para enquadrar o chão sem inclinar a câmera
    vp1.xmin = -3.7; vp1.xmax = 3.7; vp1.ymin = -4.25; vp1.ymax = 3.15;

    // 5) DOIS pontos de fuga: câmera na horizontal (sem inclinar para baixo), mas girada em Y.
    //    Linhas de x e de z convergem; as verticais (y) continuam paralelas.
    Camera vp2;
    vp2.eye = {12.5, 3.5, 16}; vp2.at = {5, 3.5, 4};
    vp2.xmin = -3.25; vp2.xmax = 2.35; vp2.ymin = -3.3; vp2.ymax = 2.3;

    // 6) TRÊS pontos de fuga: câmera girada em Y E inclinada para baixo. x, y e z convergem.
    Camera vp3;
    vp3.eye = {13, 10, 15}; vp3.at = {5, 1.5, 4};
    vp3.xmin = -2.6; vp3.xmax = 2.0; vp3.ymin = -2.63; vp3.ymax = 1.97;

    // 7) ORTOGRÁFICA: raios paralelos e perpendiculares à janela (janela em unidades do mundo)
    Camera ortho = persp;
    ortho.proj = ORTHOGRAPHIC;
    ortho.xmin = -5.0; ortho.xmax = 5.0; ortho.ymin = -5.0; ortho.ymax = 5.0;

    // 8) OBLÍQUA (cabinet): vista de frente (as faces voltadas para a câmera aparecem sem deformar)
    //    e a profundidade "foge" a 45 graus, reduzida pela metade.
    Camera obliq;
    obliq.proj = OBLIQUE;
    obliq.eye = {5, 3.5, 16}; obliq.at = {5, 3.5, 4};
    // janela deslocada para a direita e para cima, porque a profundidade empurra os objetos nessa direção
    obliq.xmin = -2.5; obliq.xmax = 10.5; obliq.ymin = -3.1; obliq.ymax = 9.9;
    obliq.obliqueAngle = 45; obliq.obliqueScale = 0.5;


    switch (id) {
        case 0: return persp;
        case 1: return zoomOut;
        case 2: return zoomIn;
        case 3: return vp1;
        case 4: return vp2;
        case 5: return vp3;
        case 6: return ortho;
        default: return obliq;
    }
}

// ------------------------------------------------------------
// PICK (requisito 5.1): dado um pixel clicado, descobre qual objeto esta ali.
//  Dispara o MESMO raio que o render dispararia para aquele pixel e
//  devolve o objeto mais proximo que o raio acerta (ou nullptr se nao acertou nada).
// ------------------------------------------------------------
static Object* pickObject(const Scene& s, const Camera& camPrepared, int px, int py, int W, int H) {
    Ray ray = camPrepared.rayForPixel(px, py, W, H);
    Hit hit;
    if (!closestHit(s, ray, hit)) return nullptr;
    return const_cast<Object*>(hit.obj);
}

// ------------------------------------------------------------
// Estado da janela
// ------------------------------------------------------------
static const int IW = 500, IH = 500;       // tamanho da imagem renderizada (500 x 500)
static const int IMGX = 5, IMGY = 5;       // posicao da imagem dentro da janela

static Scene gScene;
static Camera gCam;
static double gCx = 0, gCy = 0, gHalf = 2.6;   // centro e meio-tamanho da janela da camera
static std::vector<uint32_t> gPixels(IW * IH);
static BITMAPINFO gBmi;
static HWND hMain, hInfo, hChk[4];                 // Lua, Farol, Lampiao, Ambiente
static Object* gSelObj = nullptr;
static Object* gPivObj = nullptr;       // objeto cujo pivo de giro esta guardado (ver refPointGiro)
static bool gHasPick = false;
static int gPickX = 0, gPickY = 0;

enum { ID_INFO = 50, ID_SLIDER = 100, ID_PRESET = 200, ID_MOVE = 300, ID_CLEAR = 310,
       ID_SAVE = 320, ID_CHK = 330, ID_LOADOBJ = 340, ID_APPLY = 350, ID_PROJ = 360, ID_ROT = 370, ID_STEP = 380,
       ID_OBJ = 600, ID_REF = 640, ID_SHOWL = 641, ID_RESET = 650, ID_MAT = 660, ID_TAB = 620, ID_LCOMBO = 630, ID_LAPPLY = 631, ID_LHALF = 632, ID_LDBL = 633,
       ID_TIMER_FULL = 400, ID_TIMER_PREV = 401, ID_EDIT = 500 };

// ---- Camera avancada: campos de texto (Eye, At, Up, d, janela, projecao, obliqua) ----
static HWND hEdEye[3], hEdAt[3], hEdUp[3], hEdD, hEdWin[4], hRad[3], hEdObAng, hEdObSc;
static HWND hEdStepMove, hEdStepRot;
// Paineis da coluna direita (Camera / Objeto / Luzes): cada controle criado entra em gPanel[k]
static std::vector<HWND> gAll, gPanel[3];
static HWND hTab[3];
static HWND hObjPos[3], hObjCol[3], hObjSc[3], hObjAx[3], hObjPiv[3], hObjAng, hObjSh[6], hMirP[3], hMirN[3];
static HWND hLCombo, hLPos[3], hLDir[3], hLCol[3];
static HWND hRefX, hRefY, hRefZ, hRefTyped;   // PONTO DE REFERENCIA das transformacoes (3 listas + caixa "ponto digitado")
static HWND hShDeg, hShCombo, hShAng;                              // cisalhamento: caixa "em graus" (fator = tan do angulo)
static HWND hLCone[2], hLAtt[3], hShowL;        // spot: cone interno/externo | atenuacao a b c | "mostrar luzes na imagem"
static Vec3 gAmbSave;                           // luz ambiente guardada enquanto a caixa "Ambiente" esta desligada
static bool gAmbOff = false;
static HWND hMatKa[3], hMatKd[3], hMatKs[3], hMatKe[3], hMatN, hMatKr, hMatNome, hMatList, hMatDest;
static void fillObjPanel();
static void fillMatPanel();
static void fillLightPanel();      // passo dos botoes de mover (unidades) e de girar (graus)
static HWND hAdv[16];                       // todos os campos de texto, na ordem do TAB
static int nAdv = 0;

// Camera pronta para uso (evita casos que dariam divisao por zero)
static Camera prepCamera() {
    Camera c = gCam;
    if (length(c.eye - c.at) < 1e-3) c.eye = c.at + Vec3(0, 0, 1);
    Vec3 wn = normalize(c.eye - c.at);
    if (length(cross(c.up, wn)) < 1e-6) c.up = Vec3(0, 0, -1);   // olhando reto para baixo/cima
    c.updateBasis();
    return c;
}

static uint32_t toPixel(const Vec3& c) {
    auto b = [](double v) { if (v < 0) v = 0; if (v > 1) v = 1; return (uint32_t)(v * 255.0 + 0.5); };
    return (b(c.x) << 16) | (b(c.y) << 8) | b(c.z);
}

// ------------------------------------------------------------
// RENDER EM PARALELO: divide as linhas da imagem entre todos os núcleos do processador,
// usando threads do próprio Windows (não precisa de OpenMP nem de DLL extra).
// Cada thread pega a próxima linha livre (contador atômico) até acabarem as linhas.
// ------------------------------------------------------------
struct RowJob {
    void (*fn)(int row, void* ctx);   // o que fazer com cada linha
    void* ctx;
    int rows, step;
    volatile LONG next;               // próxima linha livre
};

static DWORD WINAPI rowWorker(LPVOID p) {
    RowJob* job = (RowJob*)p;
    for (;;) {
        LONG j = InterlockedExchangeAdd(&job->next, job->step);
        if (j >= job->rows) break;
        job->fn((int)j, job->ctx);
    }
    return 0;
}

static int numThreads() {
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    int n = (int)si.dwNumberOfProcessors;
    if (n < 1) n = 1;
    if (n > 64) n = 64;
    return n;
}

// Chama fn(j, ctx) para j = 0, step, 2*step, ... < rows, em várias threads
static void parallelRows(int rows, int step, void (*fn)(int, void*), void* ctx) {
    RowJob job;
    job.fn = fn; job.ctx = ctx; job.rows = rows; job.step = step; job.next = 0;
    static const int N = numThreads();
    HANDLE th[64];
    int created = 0;
    for (int k = 1; k < N; k++) {                        // N-1 threads extras...
        th[created] = CreateThread(NULL, 0, rowWorker, &job, 0, NULL);
        if (th[created]) created++;
    }
    rowWorker(&job);                                     // ...e a thread principal também trabalha
    if (created) WaitForMultipleObjects(created, th, TRUE, INFINITE);
    for (int k = 0; k < created; k++) CloseHandle(th[k]);
}

// Renderiza a imagem. step = 1 -> completo (500x500).
// step = 2 -> previa rapida em blocos de 2x2 (usada enquanto o slider esta sendo arrastado;
//             a imagem completa vem quando o slider e solto).
struct FrameCtx { Camera cam; int step; };

static void renderFrameRow(int j, void* p) {
    const FrameCtx& fc = *(const FrameCtx*)p;
    int step = fc.step;
    for (int i = 0; i < IW; i += step) {
        Ray ray = fc.cam.rayForPixel(i, j, IW, IH);
        uint32_t px = toPixel(trace(gScene, ray, 2));
        for (int jj = j; jj < j + step && jj < IH; jj++)
            for (int ii = i; ii < i + step && ii < IW; ii++) gPixels[jj * IW + ii] = px;
    }
}

static void renderFrame(int step) {
    FrameCtx fc;
    fc.cam = prepCamera();
    fc.step = step;
    gSelected = gDestaque ? gSelObj : nullptr;
    parallelRows(IH, step, renderFrameRow, &fc);
    RECT r = {IMGX, IMGY, IMGX + IW, IMGY + IH};
    InvalidateRect(hMain, &r, FALSE);
    UpdateWindow(hMain);
}

static void updateInfo(const char* extra = nullptr) {
    std::string b;
    if (extra) b = extra;
    else if (!gSelObj) b = infoCena(gScene);
    else b = infoObjeto(gSelObj, gScene);
    SetWindowTextA(hInfo, b.c_str());
    if (!extra) { fillObjPanel(); fillMatPanel(); }
}

// ------------------------------------------------------------
// CAMERA AVANCADA (requisitos 2.1 e 2.2): Eye, At, Up, distancia focal d, os 4 limites
// da janela (xmin, xmax, ymin, ymax), tipo de projecao e parametros da obliqua.
// Os campos de texto mostram sempre a camera atual; "Aplicar" (ou Enter) le os campos.
// ------------------------------------------------------------
static void syncAdvanced();

static void setNum(HWND h, double v) {
    char b[48];
    std::sprintf(b, "%g", v);
    SetWindowTextA(h, b);
}

// Le um numero de um campo de texto (aceita 2.5 e 2,5). Devolve false se nao for um numero.
static bool getNum(HWND h, double& out) {
    char b[64];
    GetWindowTextA(h, b, sizeof(b));
    for (char* p = b; *p; p++) if (*p == ',') *p = '.';
    char* end = nullptr;
    out = std::strtod(b, &end);
    if (end == b) return false;
    while (*end == ' ') end++;
    return *end == 0;
}

// Camera -> campos de texto
static void syncAdvanced() {
    for (int k = 0; k < 3; k++) {
        setNum(hEdEye[k], k == 0 ? gCam.eye.x : k == 1 ? gCam.eye.y : gCam.eye.z);
        setNum(hEdAt[k],  k == 0 ? gCam.at.x  : k == 1 ? gCam.at.y  : gCam.at.z);
        setNum(hEdUp[k],  k == 0 ? gCam.up.x  : k == 1 ? gCam.up.y  : gCam.up.z);
    }
    setNum(hEdD, gCam.d);
    setNum(hEdWin[0], gCam.xmin); setNum(hEdWin[1], gCam.xmax);
    setNum(hEdWin[2], gCam.ymin); setNum(hEdWin[3], gCam.ymax);
    setNum(hEdObAng, gCam.obliqueAngle);
    setNum(hEdObSc, gCam.obliqueScale);
    for (int k = 0; k < 3; k++)
        SendMessage(hRad[k], BM_SETCHECK, (int)gCam.proj == k ? BST_CHECKED : BST_UNCHECKED, 0);
}

// Campos de texto -> camera (so muda se TODOS os valores forem validos)
static void applyAdvanced() {
    double e[3], a[3], u[3], d, w[4], ang, sc;
    bool ok = true;
    for (int k = 0; k < 3; k++) ok = getNum(hEdEye[k], e[k]) && getNum(hEdAt[k], a[k]) && getNum(hEdUp[k], u[k]) && ok;
    for (int k = 0; k < 4; k++) ok = getNum(hEdWin[k], w[k]) && ok;
    ok = getNum(hEdD, d) && getNum(hEdObAng, ang) && getNum(hEdObSc, sc) && ok;
    if (!ok) { updateInfo("Valor invalido nos campos da\ncamera. Use numeros (ex.: 2.5)."); return; }

    Vec3 eye(e[0], e[1], e[2]), at(a[0], a[1], a[2]), up(u[0], u[1], u[2]);
    if (length(eye - at) < 1e-6) { updateInfo("Eye e At nao podem ser iguais."); return; }
    if (length(up) < 1e-9)       { updateInfo("Up nao pode ser (0, 0, 0)."); return; }
    if (!(d > 0))                { updateInfo("A distancia focal d deve ser > 0."); return; }
    if (!(w[0] < w[1]) || !(w[2] < w[3])) { updateInfo("A janela precisa de xmin < xmax\ne ymin < ymax."); return; }

    gCam.eye = eye; gCam.at = at; gCam.up = up; gCam.d = d;
    gCam.xmin = w[0]; gCam.xmax = w[1]; gCam.ymin = w[2]; gCam.ymax = w[3];
    gCam.obliqueAngle = ang; gCam.obliqueScale = sc;
    gCx = (gCam.xmin + gCam.xmax) / 2; gCy = (gCam.ymin + gCam.ymax) / 2;
    gHalf = (gCam.xmax - gCam.xmin) / 2;
    syncAdvanced();                     // reescreve os campos com a camera aplicada
    updateInfo("Camera aplicada.");
    renderFrame(1);
}


// ------------------------------------------------------------
// PAINEL OBJETO: posicao, cor e transformacoes do objeto selecionado (pick), tudo digitado.
// Cada acao e UMA matriz 4x4 aplicada por cima das anteriores (Object::apply):
//   Ir para = T(destino - centro) | Escala = T(c) S T(-c) | Eixo = T(c) Rquat T(-c)
//   Cisalhamento = T(c) H T(-c)   | Espelho = reflexao pelo plano (ponto, normal)
// ------------------------------------------------------------
// RESETAR TUDO: refaz a cena do zero (buildScene), volta a camera e as luzes ao inicio e solta a selecao.
// Objetos carregados com "Carregar .obj..." tambem somem, porque a cena inteira e reconstruida.
static void resetAll() {
    if (MessageBoxA(hMain, "Resetar o projeto inteiro (objetos, cores, luzes e camera)?", "Resetar tudo",
                    MB_YESNO | MB_ICONQUESTION) != IDYES) return;
    gSelObj = nullptr; gSelected = nullptr; gHasPick = false; gPivObj = nullptr;
    gScene = Scene();                    // cena vazia (solta os objetos antigos)
    buildScene(gScene);                  // mesma construcao do inicio do programa
    for (int k = 0; k < 4; k++) SendMessage(hChk[k], BM_SETCHECK, BST_CHECKED, 0);
    gAmbOff = false;
    gCam = Camera();                     // camera padrao
    gCx = (gCam.xmin + gCam.xmax) / 2; gCy = (gCam.ymin + gCam.ymax) / 2;
    gHalf = (gCam.xmax - gCam.xmin) / 2;
    syncAdvanced();
    fillLightPanel();
    updateInfo();
    renderFrame(1);
}

static bool getVec(HWND* h, int n, double* v) {
    for (int k = 0; k < n; k++) if (!getNum(h[k], v[k])) return false;
    return true;
}
static void setVec(HWND* h, int n, const double* v) { for (int k = 0; k < n; k++) setNum(h[k], v[k]); }

static void fillObjPanel() {
    if (!gSelObj || !hObjPos[0]) return;
    Vec3 lo, hi;
    if (gSelObj->bounds(lo, hi)) {
        Vec3 c = (lo + hi) * 0.5;
        double v[3] = {c.x, c.y, c.z};
        setVec(hObjPos, 3, v);
    }
    const Vec3& d = gSelObj->mat.kd;
    double w[3] = {d.x, d.y, d.z};
    setVec(hObjCol, 3, w);
}

// ------------------------------------------------------------
// LUZES LIGADAS AOS OBJETOS: a esfera "lua" e a fonte direcional, a "lampada" e a luz pontual do farol
// e o "lampiao" e o spot. Mover a esfera (botoes X+, "Ir para"...) move a luz de verdade, e mudar a luz
// na aba Luzes move a esfera. Assim a sombra muda quando voce mexe no "sol" ou na lampada.
// ------------------------------------------------------------
static const Vec3 kCentroCena(5.0, 0.5, 5.0);        // para onde a luz direcional aponta (centro da cena)

static Object* achaObj(const char* nome) {
    for (auto& o : gScene.objects) if (o->name == nome) return o.get();
    return nullptr;
}
static bool centroDe(const Object* o, Vec3& c) {
    Vec3 lo, hi;
    if (!o || !o->bounds(lo, hi)) return false;
    c = (lo + hi) * 0.5;
    return true;
}
static const char* esferaDaLuz(const Light& L) {
    return L.type == Light::LIGHT_DIRECTIONAL ? "lua" : L.type == Light::LIGHT_POINT ? "lampada" : "lampiao";
}
static void moveCentroPara(const char* nome, Vec3 novo) {
    Object* o = achaObj(nome);
    Vec3 c;
    if (o && centroDe(o, c)) o->apply(translation(novo - c));
}
// objeto -> luz (chamar depois de mover/girar/escalar um objeto)
static void syncLights() {
    for (Light& L : gScene.lights) {
        Vec3 c;
        if (!centroDe(achaObj(esferaDaLuz(L)), c)) continue;
        if (L.type == Light::LIGHT_DIRECTIONAL) {
            Vec3 d = kCentroCena - c;
            if (length(d) > 1e-6) L.dir = normalize(d);       // direcional: so a DIRECAO importa
        } else {
            L.pos = c;
        }
    }
}

// PONTO DE REFERENCIA das transformacoes (escala, giro e cisalhamento): o ponto que FICA PARADO.
//   Cada eixo escolhe uma posicao na caixa do objeto: minimo, centro ou maximo (listas X, Y, Z).
//   Ex.: Y = "base" -> o objeto cresce so para cima; X = "esquerda" -> estica so para a direita.
//   Padrao: X centro, Y base, Z centro (o objeto fica apoiado no chao).
//   Ou, com a caixa "Usar o ponto digitado" marcada, vale o ponto dos campos px py pz.
// Matriz final = T(ref) * Transformacao * T(-ref), feita por around().
static bool refPoint(const Vec3& lo, const Vec3& hi, Vec3& out) {
    if (SendMessage(hRefTyped, BM_GETCHECK, 0, 0) == BST_CHECKED) {
        double pv[3];
        if (!getVec(hObjPiv, 3, pv)) { updateInfo("Ponto digitado invalido:\ndigite 3 numeros nos campos\n\"Ponto digitado\"."); return false; }
        out = Vec3(pv[0], pv[1], pv[2]);
        return true;
    }
    auto pega = [](HWND h, double mn, double mx) {
        int i = (int)SendMessage(h, CB_GETCURSEL, 0, 0);
        return i == 0 ? mn : i == 2 ? mx : (mn + mx) * 0.5;
    };
    out = Vec3(pega(hRefX, lo.x, hi.x), pega(hRefY, lo.y, hi.y), pega(hRefZ, lo.z, hi.z));
    return true;
}

// PIVO DOS GIROS: o ponto de referencia e calculado UMA vez (na caixa do objeto como ele esta) e fica guardado enquanto voce so
// gira o mesmo objeto com a mesma escolha. Sem isso, cada clique recalculava o pivo na caixa ja girada ("base" e "centro" da caixa
// mudam a cada giro) e o objeto saia andando: 24 giros de 15 graus nao voltavam ao lugar. Qualquer outra acao (mover, escalar,
// cisalhar, espelhar, ir para) apaga a memoria do pivo.
static Vec3 gPivPt;
static int gPivKey = -1;
static bool refPointGiro(const Vec3& lo, const Vec3& hi, Vec3& out) {
    if (SendMessage(hRefTyped, BM_GETCHECK, 0, 0) == BST_CHECKED) return refPoint(lo, hi, out);   // ponto digitado ja e fixo
    int key = (int)SendMessage(hRefX, CB_GETCURSEL, 0, 0) * 9 + (int)SendMessage(hRefY, CB_GETCURSEL, 0, 0) * 3 +
              (int)SendMessage(hRefZ, CB_GETCURSEL, 0, 0);
    if (gPivObj == gSelObj && gPivKey == key) { out = gPivPt; return true; }
    if (!refPoint(lo, hi, out)) return false;
    gPivObj = gSelObj; gPivPt = out; gPivKey = key;
    return true;
}

static void objectAction(int k) {
    if (!gSelObj) { updateInfo("Selecione um objeto: clique nele\nna imagem (pick)."); return; }
    if (k != 3) gPivObj = nullptr;                             // so o giro por eixo arbitrario mantem o pivo guardado
    Vec3 lo, hi;
    if (!gSelObj->bounds(lo, hi)) { updateInfo("Este objeto nao tem caixa:\ncentro indefinido."); return; }
    Vec3 c = (lo + hi) * 0.5;
    double v[6], w[3];
    const char* bad = "Valores invalidos:\ndigite apenas numeros.";
    switch (k) {
    case 0:                                                    // IR PARA: leva o centro ate (x, y, z)
        if (!getVec(hObjPos, 3, v)) { updateInfo(bad); return; }
        gSelObj->apply(translation(Vec3(v[0] - c.x, v[1] - c.y, v[2] - c.z)));
        break;
    case 1: {                                                  // COR (kd = cor; ka = 40% dela; tira a textura)
        if (!getVec(hObjCol, 3, v) || v[0] < 0 || v[1] < 0 || v[2] < 0 || v[0] > 1 || v[1] > 1 || v[2] > 1) {
            updateInfo("Cor invalida: R, G e B entre 0 e 1."); return;
        }
        Material& m = gSelObj->mat;
        m.kd = Vec3(v[0], v[1], v[2]); m.ka = m.kd * 0.4; m.tex = nullptr; m.nome = "Cor personalizada";
        break;
    }
    case 2: {                                                  // ESCALA em torno do PONTO DE REFERENCIA
        if (!getVec(hObjSc, 3, v)) { updateInfo(bad); return; }
        if (v[0] == 0 || v[1] == 0 || v[2] == 0) { updateInfo("Escala nao pode ser 0."); return; }
        Vec3 ref;
        if (!refPoint(lo, hi, ref)) return;
        gSelObj->apply(around(scaling(Vec3(v[0], v[1], v[2])), ref));
        break;
    }
    case 3: {                                                  // ROTACAO por EIXO ARBITRARIO (quaternio)
        double ang;
        if (!getVec(hObjAx, 3, v) || !getNum(hObjAng, ang)) { updateInfo(bad); return; }
        Vec3 ax(v[0], v[1], v[2]);
        if (length(ax) < 1e-9) { updateInfo("O eixo nao pode ser (0,0,0)."); return; }
        // O eixo passa pelo PONTO DE REFERENCIA (a "dobradica"): base, centro ou ponto digitado.
        Vec3 pivo;
        if (!refPointGiro(lo, hi, pivo)) return;
        gSelObj->apply(around(Quat::fromAxisAngle(normalize(ax), ang).toMatrix(), pivo));
        break;
    }
    case 4: {                                                  // CISALHAMENTO em torno do PONTO DE REFERENCIA
        if (!getVec(hObjSh, 6, v)) { updateInfo(bad); return; }
        if (SendMessage(hShDeg, BM_GETCHECK, 0, 0) == BST_CHECKED) {   // modo GRAUS: um so cisalhamento, fator = tan(angulo)
            double ang;
            if (!getNum(hShAng, ang)) { updateInfo("Digite o angulo em graus (so numero)."); return; }
            if (ang <= -89.99 || ang >= 89.99) { updateInfo("Cisalhamento em graus: angulo entre\n-89.99 e 89.99 (tan de 90 nao existe)."); return; }
            int q = (int)SendMessage(hShCombo, CB_GETCURSEL, 0, 0);
            if (q < 0 || q > 5) q = 0;
            for (int i = 0; i < 6; i++) v[i] = 0;
            v[q] = std::tan(ang * PI / 180);
        }
        Vec3 ref;
        if (!refPoint(lo, hi, ref)) return;
        gSelObj->apply(around(shearing(v[0], v[1], v[2], v[3], v[4], v[5]), ref));
        break;
    }
    default: {                                                 // ESPELHO pelo plano (ponto, normal)
        if (!getVec(hMirP, 3, v) || !getVec(hMirN, 3, w)) { updateInfo(bad); return; }
        Vec3 n(w[0], w[1], w[2]);
        if (length(n) < 1e-9) { updateInfo("A normal do plano nao pode ser 0."); return; }
        gSelObj->apply(mirrorPlane(Vec3(v[0], v[1], v[2]), normalize(n)));
        break;
    }
    }
    syncLights();                                              // se mexeu na lua/lampada/lampiao, a luz acompanha
    gScene.updateBoxes();
    gHasPick = false;
    updateInfo();
    renderFrame(1);
}

// ------------------------------------------------------------
// PAINEL LUZES: ambiente, direcional (lua), pontual (farol) e spot (lampiao).
// Cor = intensidade (R G B); posicao / direcao conforme o tipo.
// ------------------------------------------------------------
static void fillLightPanel() {
    int s = (int)SendMessage(hLCombo, CB_GETCURSEL, 0, 0);
    if (s < 0) s = 0;
    double z[3] = {0, 0, 0};
    setVec(hLPos, 3, z); setVec(hLDir, 3, z);
    if (s == 0) {
        double c[3] = {gScene.ambient.x, gScene.ambient.y, gScene.ambient.z};
        setVec(hLCol, 3, c);
    } else if ((size_t)(s - 1) < gScene.lights.size()) {
        const Light& L = gScene.lights[s - 1];
        double p[3] = {L.pos.x, L.pos.y, L.pos.z}, d[3] = {L.dir.x, L.dir.y, L.dir.z}, c[3] = {L.color.x, L.color.y, L.color.z};
        if (L.type == Light::LIGHT_DIRECTIONAL) {                  // lua: a "posicao" e o centro da esfera da lua
            Vec3 cl;
            if (!centroDe(achaObj("lua"), cl)) cl = kCentroCena - L.dir * 22.0;
            double pl[3] = {cl.x, cl.y, cl.z};
            setVec(hLPos, 3, pl);
        } else setVec(hLPos, 3, p);
        if (L.type != Light::LIGHT_POINT) setVec(hLDir, 3, d);
        setVec(hLCol, 3, c);
        if (L.type == Light::LIGHT_SPOT) {
            setNum(hLCone[0], std::acos(L.innerCos) * 180 / PI);
            setNum(hLCone[1], std::acos(L.outerCos) * 180 / PI);
        }
        if (L.type != Light::LIGHT_DIRECTIONAL) { setNum(hLAtt[0], L.a); setNum(hLAtt[1], L.b); setNum(hLAtt[2], L.c); }
    }
    if (s == 0 || (size_t)(s - 1) >= gScene.lights.size() || gScene.lights[s - 1].type != Light::LIGHT_SPOT) {
        SetWindowTextA(hLCone[0], ""); SetWindowTextA(hLCone[1], "");
    }
    if (s == 0 || (size_t)(s - 1) >= gScene.lights.size() || gScene.lights[s - 1].type == Light::LIGHT_DIRECTIONAL) {
        for (int k = 0; k < 3; k++) SetWindowTextA(hLAtt[k], "");
    }
}

static void lightAction(int what) {                           // 0 = aplicar, 1 = intensidade x0.5, 2 = x2
    int s = (int)SendMessage(hLCombo, CB_GETCURSEL, 0, 0);
    if (s < 0) s = 0;
    double col[3];
    if (!getVec(hLCol, 3, col) || col[0] < 0 || col[1] < 0 || col[2] < 0) {
        updateInfo("Cor/intensidade da luz invalida:\n3 numeros maiores ou iguais a 0."); return;
    }
    double f = (what == 1) ? 0.5 : (what == 2) ? 2.0 : 1.0;
    Vec3 color(col[0] * f, col[1] * f, col[2] * f);
    if (s == 0) {
        gScene.ambient = color;
        if (gAmbOff) { gAmbOff = false; SendMessage(hChk[3], BM_SETCHECK, BST_CHECKED, 0); }   // editou: liga de volta
    } else if ((size_t)(s - 1) < gScene.lights.size()) {
        Light& L = gScene.lights[s - 1];
        double p[3], d[3];
        bool luaPorPosicao = false;
        if (L.type == Light::LIGHT_DIRECTIONAL) {
            // LUA: voce pode digitar a POSICAO da lua (a direcao vira "da lua ate o centro da cena")
            // ou a DIRECAO (a lua vai para o lado de onde a luz vem). Vale o campo que voce mudou.
            if (!getVec(hLPos, 3, p)) { updateInfo("Posicao invalida: digite 3 numeros."); return; }
            Vec3 np(p[0], p[1], p[2]), cl;
            if (!centroDe(achaObj("lua"), cl)) cl = kCentroCena - L.dir * 22.0;
            if (length(np - cl) > 1e-3) {
                Vec3 dd = kCentroCena - np;
                if (length(dd) < 1e-6) { updateInfo("A lua nao pode ficar no centro da cena\n(de la sairia luz para lugar nenhum)."); return; }
                L.dir = normalize(dd);
                moveCentroPara("lua", np);
                luaPorPosicao = true;
            }
        } else {
            if (!getVec(hLPos, 3, p)) { updateInfo("Posicao invalida: digite 3 numeros."); return; }
            L.pos = Vec3(p[0], p[1], p[2]);
            moveCentroPara(esferaDaLuz(L), L.pos);                // a esfera da lampada acompanha a luz
        }
        if (L.type != Light::LIGHT_POINT && !luaPorPosicao) {
            if (!getVec(hLDir, 3, d) || length(Vec3(d[0], d[1], d[2])) < 1e-9) {
                updateInfo("Direcao invalida: 3 numeros, nao todos 0."); return;
            }
            L.dir = normalize(Vec3(d[0], d[1], d[2]));
            if (L.type == Light::LIGHT_DIRECTIONAL) {             // a lua vai para o lado de onde a luz vem
                Vec3 c; double dist = 22;
                if (centroDe(achaObj("lua"), c) && length(c - kCentroCena) > 1) dist = length(c - kCentroCena);
                moveCentroPara("lua", kCentroCena - L.dir * dist);
            }
        }
        if (L.type == Light::LIGHT_SPOT) {                        // FOCO: cone interno (luz cheia) e externo (luz zero)
            double ci, ce;
            if (!getNum(hLCone[0], ci) || !getNum(hLCone[1], ce) || ci < 0 || ce > 89 || ci >= ce) {
                updateInfo("Cone invalido: interno < externo,\nentre 0 e 89 graus."); return;
            }
            L.innerCos = std::cos(ci * PI / 180); L.outerCos = std::cos(ce * PI / 180);
        }
        if (L.type != Light::LIGHT_DIRECTIONAL) {                 // atenuacao 1/(a + b d + c d^2)
            double at[3];
            if (!getVec(hLAtt, 3, at) || at[0] < 0 || at[1] < 0 || at[2] < 0 || (at[0] + at[1] + at[2]) <= 0) {
                updateInfo("Atenuacao invalida: a, b, c >= 0\ne nao todos 0."); return;
            }
            L.a = at[0]; L.b = at[1]; L.c = at[2];
        }
        L.color = color;
        gScene.updateBoxes();
    }
    fillLightPanel();
    updateInfo("Luz alterada.");
    renderFrame(1);
}

// ------------------------------------------------------------
// PAINEL MATERIAL: todos os parametros de brilho/cor do objeto selecionado (modelo de Phong):
//   ka = ambiente | kd = difuso | ks = especular | n = brilho (shininess) | ke = emissao (luz propria) | kr = reflexao
// shade(): cor = ke + ka*ambiente + soma das luzes (kd*N.L + ks*(R.V)^n). ke = 0 apaga a luz propria do objeto.
// A lista permite escolher qualquer objeto pelo nome (inclusive a lua, que fica fora da imagem e nao da para clicar).
// ------------------------------------------------------------
static void fillMatPanel() {
    if (!hMatList) return;
    SendMessage(hMatList, CB_RESETCONTENT, 0, 0);
    int sel = -1, i = 0;
    for (auto& up : gScene.objects) {
        SendMessageA(hMatList, CB_ADDSTRING, 0, (LPARAM)up->name.c_str());
        if (up.get() == gSelObj) sel = i;
        i++;
    }
    SendMessage(hMatList, CB_SETCURSEL, sel, 0);
    if (!gSelObj) {
        SetWindowTextA(hMatNome, "Sem selecao: clique num objeto ou use a lista.");
        HWND* campos[4] = {hMatKa, hMatKd, hMatKs, hMatKe};
        for (int g = 0; g < 4; g++) for (int k = 0; k < 3; k++) SetWindowTextA(campos[g][k], "");
        SetWindowTextA(hMatN, ""); SetWindowTextA(hMatKr, "");
        return;
    }
    const Material& m = gSelObj->mat;
    std::string t = "Material: " + (m.nome.empty() ? std::string("(sem nome)") : m.nome);
    if (m.tex) t += " [textura]";
    SetWindowTextA(hMatNome, t.c_str());
    double a[3] = {m.ka.x, m.ka.y, m.ka.z}, d[3] = {m.kd.x, m.kd.y, m.kd.z}, sp[3] = {m.ks.x, m.ks.y, m.ks.z}, e[3] = {m.ke.x, m.ke.y, m.ke.z};
    setVec(hMatKa, 3, a); setVec(hMatKd, 3, d); setVec(hMatKs, 3, sp); setVec(hMatKe, 3, e);
    setNum(hMatN, m.shininess); setNum(hMatKr, m.kr);
}

static void materialAction(int what) {                        // 0 = aplicar os campos, 1 = so apagar a emissao (ke = 0)
    if (!gSelObj) { updateInfo("Selecione um objeto: clique nele\nna imagem ou escolha na aba Material."); return; }
    Material& m = gSelObj->mat;
    std::string extra;
    if (what == 1) {
        m.ke = Vec3(0, 0, 0);
    } else {
        double a[3], d[3], sp[3], e[3], n, kr;
        if (!getVec(hMatKa, 3, a) || !getVec(hMatKd, 3, d) || !getVec(hMatKs, 3, sp) || !getVec(hMatKe, 3, e) ||
            !getNum(hMatN, n) || !getNum(hMatKr, kr)) { updateInfo("Material invalido: digite so numeros."); return; }
        for (int k = 0; k < 3; k++)
            if (a[k] < 0 || d[k] < 0 || sp[k] < 0 || e[k] < 0) { updateInfo("ka, kd, ks e ke: numeros >= 0."); return; }
        if (n < 1) { updateInfo("Brilho n (shininess): numero >= 1."); return; }
        if (kr < 0 || kr > 1) { updateInfo("Reflexao kr: entre 0 e 1."); return; }
        bool mudouCor = length(Vec3(a[0], a[1], a[2]) - m.ka) > 1e-6 || length(Vec3(d[0], d[1], d[2]) - m.kd) > 1e-6;
        m.ka = Vec3(a[0], a[1], a[2]); m.kd = Vec3(d[0], d[1], d[2]); m.ks = Vec3(sp[0], sp[1], sp[2]);
        m.ke = Vec3(e[0], e[1], e[2]); m.shininess = n; m.kr = kr;
        if (mudouCor && m.tex) { m.tex = nullptr; extra = "textura tirada para a cor valer"; }
    }
    if (m.nome.find("(editado)") == std::string::npos) m.nome += " (editado)";
    if (extra.empty()) updateInfo();
    else { std::string msg = "Material alterado:\n" + extra + "."; updateInfo(msg.c_str()); }
    fillMatPanel();
    renderFrame(1);
}

static void showPanel(int k) {
    for (int p = 0; p < 3; p++)
        for (HWND h : gPanel[p]) ShowWindow(h, p == k ? SW_SHOW : SW_HIDE);
    if (k == 1) { fillObjPanel(); fillMatPanel(); }
    if (k == 2) fillLightPanel();
}

// ------------------------------------------------------------
// CAMERA PELO TECLADO (fluida): segurar a tecla repete; cada passo mostra uma previa rapida
// (renderFrame(2)) e a imagem completa sai 0,25 s depois da ultima tecla.
//   setas: andar (frente/tras/lados) | PgUp/PgDn: subir/descer | A/D: girar | W/S: olhar cima/baixo
// ------------------------------------------------------------
static Vec3 rotAround(Vec3 v, Vec3 axis, double deg) {        // formula de Rodrigues
    double a = deg * PI / 180, c = std::cos(a), s = std::sin(a);
    return v * c + cross(axis, v) * s + axis * (dot(axis, v) * (1 - c));
}

static bool navCamera(WPARAM key) {
    Vec3 f = normalize(gCam.at - gCam.eye), up = normalize(gCam.up), r = normalize(cross(f, up));
    double dist = length(gCam.at - gCam.eye), mv = 0.4, ang = 4.0;
    Vec3 d(0, 0, 0);
    switch (key) {
    case VK_UP:    d = f * mv; break;
    case VK_DOWN:  d = f * (-mv); break;
    case VK_RIGHT: d = r * mv; break;
    case VK_LEFT:  d = r * (-mv); break;
    case VK_PRIOR: d = up * mv; break;
    case VK_NEXT:  d = up * (-mv); break;
    case 'A': case 'D': {
        Vec3 nf = rotAround(f, up, key == 'A' ? ang : -ang);
        gCam.at = gCam.eye + nf * dist;
        break;
    }
    case 'W': case 'S': {
        Vec3 nf = rotAround(f, r, key == 'W' ? ang : -ang);
        if (std::fabs(dot(nf, up)) > 0.98) return true;        // nao deixa virar de cabeca para baixo
        gCam.at = gCam.eye + nf * dist;
        break;
    }
    default: return false;
    }
    gCam.eye += d; gCam.at += d;
    syncAdvanced();
    renderFrame(2);
    SetTimer(hMain, ID_TIMER_FULL, 250, NULL);
    return true;
}

static void loadPreset(int id) {
    gCam = makePreset(id);
    gCx = (gCam.xmin + gCam.xmax) / 2; gCy = (gCam.ymin + gCam.ymax) / 2;
    gHalf = (gCam.xmax - gCam.xmin) / 2;
    syncAdvanced();
}

static HWND mk(const char* cls, const char* txt, DWORD style, int x, int y, int w, int h, int id) {
    HWND c = CreateWindowExA(0, cls, txt, WS_CHILD | WS_VISIBLE | style, x, y, w, h, hMain,
                             (HMENU)(INT_PTR)id, GetModuleHandle(NULL), NULL);
    gAll.push_back(c);
    return c;
}

static BOOL CALLBACK setFontProc(HWND h, LPARAM) {
    SendMessage(h, WM_SETFONT, (WPARAM)GetStockObject(DEFAULT_GUI_FONT), TRUE);
    return TRUE;
}

static void createControls() {
    const int x0 = 515, pw = 280;
    hInfo = mk("STATIC", "", SS_LEFT, x0, 5, pw, 78, ID_INFO);

    mk("STATIC", "Mover o objeto selecionado:", 0, x0, 88, pw, 16, 0);
    const char* mv[6] = {"X-", "X+", "Y-", "Y+", "Z-", "Z+"};
    for (int k = 0; k < 6; k++) mk("BUTTON", mv[k], BS_PUSHBUTTON, x0 + k * 38, 106, 34, 24, ID_MOVE + k);
    mk("BUTTON", "Limpar", BS_PUSHBUTTON, x0 + 232, 106, 48, 24, ID_CLEAR);

    mk("STATIC", "Girar o objeto selecionado:", 0, x0, 136, pw, 16, 0);
    const char* rt[6] = {"Rx-", "Rx+", "Ry-", "Ry+", "Rz-", "Rz+"};
    for (int k = 0; k < 6; k++) mk("BUTTON", rt[k], BS_PUSHBUTTON, x0 + k * 38, 154, 34, 24, ID_ROT + k);

    // Passos dos botoes acima: voce escolhe quanto o objeto anda (unidades do MUNDO) e quanto gira (graus)
    mk("STATIC", "Mover (unid.):", SS_LEFT, x0, 188, 72, 16, 0);
    hEdStepMove = mk("EDIT", "0.25", WS_BORDER | ES_AUTOHSCROLL, x0 + 74, 185, 46, 20, ID_STEP);
    mk("STATIC", "Girar (graus):", SS_LEFT, x0 + 140, 188, 76, 16, 0);
    hEdStepRot = mk("EDIT", "15", WS_BORDER | ES_AUTOHSCROLL, x0 + 218, 185, 46, 20, ID_STEP + 1);

    mk("STATIC", "Visoes prontas:", 0, x0, 224, pw, 16, 0);
    for (int k = 0; k < 8; k++)
        mk("BUTTON", presetNames[k], BS_PUSHBUTTON, x0 + (k % 2) * 142, 242 + (k / 2) * 28, 138, 24, ID_PRESET + k);

    mk("STATIC", "Luzes ligadas (desmarque para apagar):", 0, x0, 364, pw, 16, 0);
    const char* ln[4] = {"Lua", "Farol", "Lampiao", "Ambiente"};
    const int lx[4] = {0, 52, 112, 192}, lw[4] = {50, 58, 78, 88};
    for (int k = 0; k < 4; k++) {
        hChk[k] = mk("BUTTON", ln[k], BS_AUTOCHECKBOX, x0 + lx[k], 382, lw[k], 20, ID_CHK + k);
        SendMessage(hChk[k], BM_SETCHECK, BST_CHECKED, 0);
    }
    mk("BUTTON", "Salvar imagem", BS_PUSHBUTTON, x0, 416, 136, 26, ID_SAVE);
    mk("BUTTON", "Carregar .obj...", BS_PUSHBUTTON, x0 + 142, 416, 138, 26, ID_LOADOBJ);

    // ---- 2a coluna: CAMERA AVANCADA (campos de texto) ----
    //   Digite os valores, use TAB para pular de campo e ENTER (ou o botao Aplicar) para gerar a imagem.
    // Abas do painel da direita
    mk("BUTTON", "Resetar tudo (cena, luzes e camera)", BS_PUSHBUTTON, x0, 504, pw, 26, ID_RESET);
    mk("STATIC", "Painel da direita (editar):", 0, x0, 452, pw, 16, 0);
    const char* tn[3] = {"Camera", "Objeto", "Luzes"};
    for (int k = 0; k < 3; k++)
        hTab[k] = mk("BUTTON", tn[k], BS_AUTORADIOBUTTON | BS_PUSHLIKE | (k == 0 ? WS_GROUP : 0), x0 + k * 94, 470, 90, 26, ID_TAB + k);
    SendMessage(hTab[0], BM_SETCHECK, BST_CHECKED, 0);

    const int x1 = 810;
    size_t s0 = gAll.size();
    auto edit = [&](int x, int y, int w) {
        HWND h = mk("EDIT", "", WS_BORDER | ES_AUTOHSCROLL, x, y, w, 20, ID_EDIT + nAdv);
        hAdv[nAdv++] = h;
        return h;
    };
    mk("STATIC", "Camera avancada (digite os valores, TAB para\navancar, ENTER ou Aplicar para gerar):", 0, x1, 5, 280, 32, 0);

    mk("STATIC", "Eye", SS_LEFT, x1, 45, 34, 16, 0);
    for (int k = 0; k < 3; k++) hEdEye[k] = edit(x1 + 40 + k * 80, 42, 72);
    mk("STATIC", "At", SS_LEFT, x1, 73, 34, 16, 0);
    for (int k = 0; k < 3; k++) hEdAt[k] = edit(x1 + 40 + k * 80, 70, 72);
    mk("STATIC", "Up", SS_LEFT, x1, 101, 34, 16, 0);
    for (int k = 0; k < 3; k++) hEdUp[k] = edit(x1 + 40 + k * 80, 98, 72);

    mk("STATIC", "d", SS_LEFT, x1, 129, 34, 16, 0);
    hEdD = edit(x1 + 40, 126, 72);
    mk("STATIC", "(so vale na perspectiva)", SS_LEFT, x1 + 118, 129, 170, 16, 0);

    mk("STATIC", "Janela (coordenadas de camera):", 0, x1, 157, 280, 16, 0);
    mk("STATIC", "xmin", SS_LEFT, x1, 179, 34, 16, 0);  hEdWin[0] = edit(x1 + 40, 176, 72);
    mk("STATIC", "xmax", SS_LEFT, x1 + 130, 179, 34, 16, 0);  hEdWin[1] = edit(x1 + 170, 176, 72);
    mk("STATIC", "ymin", SS_LEFT, x1, 207, 34, 16, 0);  hEdWin[2] = edit(x1 + 40, 204, 72);
    mk("STATIC", "ymax", SS_LEFT, x1 + 130, 207, 34, 16, 0);  hEdWin[3] = edit(x1 + 170, 204, 72);

    mk("STATIC", "Projecao:", 0, x1, 237, 280, 16, 0);
    const char* pn[3] = {"Perspectiva", "Ortografica", "Obliqua"};
    for (int k = 0; k < 3; k++)
        hRad[k] = mk("BUTTON", pn[k], BS_AUTORADIOBUTTON | (k == 0 ? WS_GROUP : 0), x1 + k * 94, 255, 92, 20, ID_PROJ + k);

    mk("STATIC", "Obliqua:  angulo (graus)", SS_LEFT, x1, 287, 130, 16, 0);
    hEdObAng = edit(x1 + 135, 284, 60);
    mk("STATIC", "escala", SS_LEFT, x1, 315, 130, 16, 0);
    hEdObSc = edit(x1 + 135, 312, 60);
    mk("STATIC", "(escala 0.5 = cabinet, 1.0 = cavalier)", SS_LEFT, x1, 337, 280, 16, 0);

    mk("BUTTON", "Aplicar", BS_PUSHBUTTON, x1, 365, 136, 28, ID_APPLY);
    mk("STATIC", "Teclado (clique na imagem antes):\nsetas = andar | PgUp/PgDn = subir/descer\nA/D = girar | W/S = olhar p/ cima/baixo", 0, x1, 410, 280, 64, 0);

    gPanel[0].assign(gAll.begin() + s0, gAll.end());

    auto Lb = [&](const char* t, int x, int y, int w) { mk("STATIC", t, SS_LEFT, x, y, w, 16, 0); };
    auto Ed = [&](int x, int y, int w, const char* t) { return mk("EDIT", t, WS_BORDER | ES_AUTOHSCROLL, x, y, w, 20, 0); };
    auto Bt = [&](const char* t, int x, int y, int w, int id) { mk("BUTTON", t, BS_PUSHBUTTON, x, y, w, 22, id); };

    // ---- Painel OBJETO ----
    size_t s1 = gAll.size();
    Lb("OBJETO selecionado (clique nele na imagem):", x1, 5, 290);
    Lb("Posicao do centro (x y z):", x1, 28, 200);
    for (int k = 0; k < 3; k++) hObjPos[k] = Ed(x1 + k * 66, 44, 62, "");
    Bt("Ir para", x1 + 204, 43, 80, ID_OBJ + 0);
    Lb("Cor (R G B, de 0 a 1):", x1, 70, 200);
    for (int k = 0; k < 3; k++) hObjCol[k] = Ed(x1 + k * 66, 86, 62, "");
    Bt("Aplicar cor", x1 + 204, 85, 80, ID_OBJ + 1);
    Lb("Escala (sx sy sz):", x1, 112, 200);
    for (int k = 0; k < 3; k++) hObjSc[k] = Ed(x1 + k * 66, 128, 62, "1");
    Bt("Escalar", x1 + 204, 127, 80, ID_OBJ + 2);
    Lb("Girar em torno de um eixo (ex ey ez):", x1, 154, 290);
    const char* ax0[3] = {"0", "1", "0"};
    for (int k = 0; k < 3; k++) hObjAx[k] = Ed(x1 + k * 66, 170, 62, ax0[k]);
    Lb("angulo (graus):", x1, 200, 90);
    hObjAng = Ed(x1 + 95, 197, 62, "30");
    Bt("Girar", x1 + 204, 197, 80, ID_OBJ + 3);
    // PONTO DE REFERENCIA (o que fica parado): vale para escala, giro (eixo arbitrario e Rx/Ry/Rz) e cisalhamento
    Lb("Ponto de referencia (o que fica parado):", x1, 226, 288);
    auto Cb = [&](int x, const char* a0, const char* a1, const char* a2, int sel) {
        HWND h = mk("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL, x, 244, 94, 110, ID_REF);
        SendMessageA(h, CB_ADDSTRING, 0, (LPARAM)a0); SendMessageA(h, CB_ADDSTRING, 0, (LPARAM)a1); SendMessageA(h, CB_ADDSTRING, 0, (LPARAM)a2);
        SendMessage(h, CB_SETCURSEL, sel, 0);
        return h;
    };
    hRefX = Cb(x1,       "esq. (x min)",  "x centro", "dir. (x max)",   1);
    hRefY = Cb(x1 + 95,  "base (y min)",  "y centro", "topo (y max)",   0);
    hRefZ = Cb(x1 + 190, "fundo (z min)", "z centro", "frente (z max)", 1);
    hRefTyped = mk("BUTTON", "Usar o ponto digitado (campos abaixo)", BS_AUTOCHECKBOX, x1, 270, 288, 18, ID_REF + 100);
    for (int k = 0; k < 3; k++) hObjPiv[k] = Ed(x1 + k * 66, 290, 62, "");
    Lb("Cisalhamento (xy xz yx yz zx zy):", x1, 316, 192);
    hShDeg = mk("BUTTON", "em graus", BS_AUTOCHECKBOX, x1 + 198, 314, 90, 20, ID_MAT + 5);
    for (int k = 0; k < 3; k++) hObjSh[k] = Ed(x1 + k * 66, 332, 62, "0");
    for (int k = 0; k < 3; k++) hObjSh[3 + k] = Ed(x1 + k * 66, 356, 62, "0");
    Bt("Cisalhar", x1 + 204, 355, 80, ID_OBJ + 4);
    // "em graus": libera esta linha (escolhe QUAL cisalhamento e o angulo) e trava os 6 campos de fator acima
    hShCombo = mk("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL, x1, 384, 196, 200, ID_MAT + 6);
    const char* shn[6] = {"x conforme y  (xy)", "x conforme z  (xz)", "y conforme x  (yx)", "y conforme z  (yz)", "z conforme x  (zx)", "z conforme y  (zy)"};
    for (int k = 0; k < 6; k++) SendMessageA(hShCombo, CB_ADDSTRING, 0, (LPARAM)shn[k]);
    SendMessage(hShCombo, CB_SETCURSEL, 0, 0);
    hShAng = Ed(x1 + 202, 384, 48, "30");
    Lb("graus", x1 + 254, 387, 36);
    EnableWindow(hShCombo, FALSE); EnableWindow(hShAng, FALSE);
    Lb("Espelho: ponto do plano (px py pz):", x1, 414, 290);
    const char* mp0[3] = {"5", "0.5", "5"}, *mn0[3] = {"1", "0", "0"};
    for (int k = 0; k < 3; k++) hMirP[k] = Ed(x1 + k * 66, 430, 62, mp0[k]);
    Lb("normal do plano (nx ny nz):", x1, 456, 290);
    for (int k = 0; k < 3; k++) hMirN[k] = Ed(x1 + k * 66, 472, 62, mn0[k]);
    Bt("Espelhar", x1 + 204, 471, 80, ID_OBJ + 5);
    Lb("Elas se acumulam; para voltar: Resetar tudo.", x1, 500, 288);
    // MATERIAL deste objeto (so ele muda): ka, kd, ks, ke (R G B), brilho n e reflexao kr
    const int my = 522;
    Lb("MATERIAL (so deste objeto):", x1, my, 170);
    hMatDest = mk("BUTTON", "Destacar", BS_AUTOCHECKBOX, x1 + 178, my - 2, 110, 20, ID_MAT + 4);
    SendMessage(hMatDest, BM_SETCHECK, BST_CHECKED, 0);
    hMatNome = mk("STATIC", "", SS_LEFT, x1, my + 18, 290, 16, 0);
    HWND* mf[4] = {hMatKa, hMatKd, hMatKs, hMatKe};
    const char* mn[4] = {"ka", "kd", "ks", "ke"};
    for (int g = 0; g < 4; g++) {
        Lb(mn[g], x1, my + 41 + g * 24, 24);
        for (int k = 0; k < 3; k++) mf[g][k] = Ed(x1 + 26 + k * 64, my + 38 + g * 24, 60, "");
    }
    Lb("0 = apaga", x1 + 222, my + 41 + 3 * 24, 68);
    Lb("n", x1, my + 41 + 4 * 24, 24);
    hMatN = Ed(x1 + 26, my + 38 + 4 * 24, 60, "");
    Lb("kr", x1 + 100, my + 41 + 4 * 24, 24);
    hMatKr = Ed(x1 + 126, my + 38 + 4 * 24, 60, "");
    hMatList = mk("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL, x1, my + 164, 140, 200, ID_MAT + 3);
    Bt("Aplicar", x1 + 146, my + 163, 62, ID_MAT + 0);
    Bt("ke = 0", x1 + 214, my + 163, 70, ID_MAT + 1);
    gPanel[1].assign(gAll.begin() + s1, gAll.end());

    // ---- Painel LUZES ----
    size_t s2 = gAll.size();
    Lb("LUZES (escolha a luz e edite):", x1, 5, 290);
    hLCombo = mk("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL, x1, 24, 200, 140, ID_LCOMBO);
    const char* ln2[4] = {"Ambiente", "Lua (direcional)", "Farol (pontual)", "Lampiao (spot)"};
    for (int k = 0; k < 4; k++) SendMessageA(hLCombo, CB_ADDSTRING, 0, (LPARAM)ln2[k]);
    SendMessage(hLCombo, CB_SETCURSEL, 0, 0);
    Lb("Posicao (lua, farol e lampiao):", x1, 60, 290);
    for (int k = 0; k < 3; k++) hLPos[k] = Ed(x1 + k * 66, 78, 62, "0");
    Lb("Direcao (lua e lampiao; para onde aponta):", x1, 108, 290);
    for (int k = 0; k < 3; k++) hLDir[k] = Ed(x1 + k * 66, 126, 62, "0");
    Lb("Cor = intensidade (R G B, pode passar de 1):", x1, 156, 290);
    for (int k = 0; k < 3; k++) hLCol[k] = Ed(x1 + k * 66, 174, 62, "0");
    Bt("Aplicar", x1, 206, 90, ID_LAPPLY);
    Bt("Intens. x0.5", x1 + 96, 206, 92, ID_LHALF);
    Bt("Intens. x2", x1 + 194, 206, 90, ID_LDBL);
    Lb("Ligar/desligar: Lua, Farol, Lampiao, Ambiente.", x1, 240, 288);
    Lb("SPOT, foco: cone cheio / cone zero (graus):", x1, 266, 290);
    for (int k = 0; k < 2; k++) hLCone[k] = Ed(x1 + k * 66, 284, 62, "");
    Lb("menor = mais focado", x1 + 140, 287, 150);
    Lb("Atenuacao 1/(a + b*d + c*d^2) (a  b  c):", x1, 314, 288);
    for (int k = 0; k < 3; k++) hLAtt[k] = Ed(x1 + k * 66, 332, 62, "");
    hShowL = mk("BUTTON", "Mostrar a direcao da luz escolhida na imagem", BS_AUTOCHECKBOX, x1, 366, 288, 20, ID_SHOWL);
    Lb("Lua: so a DIRECAO importa (raios paralelos).", x1, 396, 288);
    Lb("Mover a lua so muda a sombra se mudar a direcao.", x1, 412, 288);
    Lb("Mover a esfera lua/lampada/lampiao move a luz.", x1, 434, 288);
    gPanel[2].assign(gAll.begin() + s2, gAll.end());

    showPanel(0);

    EnumChildWindows(hMain, setFontProc, 0);
}

struct SaveCtx { Camera cam; std::vector<Vec3>* img; };

static void saveRow(int j, void* p) {
    SaveCtx& sc = *(SaveCtx*)p;
    for (int i = 0; i < IW; i++) {
        Ray ray = sc.cam.rayForPixel(i, j, IW, IH);
        (*sc.img)[j * IW + i] = trace(gScene, ray, 2);
    }
}

static void saveCurrent() {
    std::vector<Vec3> img(IW * IH);
    SaveCtx sc;
    sc.cam = prepCamera();
    sc.img = &img;
    gSelected = nullptr;                                   // salva sem o destaque amarelo
    parallelRows(IH, 1, saveRow, &sc);
    saveBMP("saida_gui.bmp", img, IW, IH);
    gSelected = gDestaque ? gSelObj : nullptr;
    updateInfo("Imagem 500x500 salva em\nsaida_gui.bmp");
}

// ------------------------------------------------------------
// Botao "Carregar .obj...": escolhe um arquivo, cria uma malha com ele e coloca
// no meio da cena (1.5 de tamanho, apoiado no chao). O modelo ja fica selecionado,
// entao da para move-lo com os botoes X-/X+/... como qualquer objeto.
// ------------------------------------------------------------
static void loadObjFromDialog() {
    char file[MAX_PATH] = "";
    OPENFILENAMEA ofn;
    std::memset(&ofn, 0, sizeof(ofn));
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = hMain;
    ofn.lpstrFilter = "Modelos OBJ (*.obj)\0*.obj\0Todos os arquivos\0*.*\0";
    ofn.lpstrFile = file;
    ofn.nMaxFile = MAX_PATH;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;   // nao muda a pasta atual
    if (!GetOpenFileNameA(&ofn)) return;                                   // cancelou

    const char* nome = std::strrchr(file, '\\');
    nome = nome ? nome + 1 : file;
    Material cinza {{0.25, 0.25, 0.27}, {0.70, 0.70, 0.75}, {0.40, 0.40, 0.40}, 30}; cinza.nome = "Cinza (.obj carregado)";
    std::unique_ptr<Mesh> m(new Mesh(nome, cinza));
    SetCursor(LoadCursor(NULL, IDC_WAIT));
    int n = loadOBJ(*m, file, 1.5);
    if (n == 0) {
        MessageBoxA(hMain, "Nao consegui ler nenhuma face nesse arquivo.", "Carregar .obj", MB_OK | MB_ICONWARNING);
        return;
    }
    m->apply(translation({4.8, 0.5, 4.3}));            // lugar livre no chao
    gSelObj = gScene.add(m.release());
    gScene.updateBoxes();                                // objeto novo: refaz as caixas da cena
    gHasPick = false;
    char b[400];
    std::sprintf(b, "Carregado: %s\n%d triangulos (selecionado:\nuse X-/X+... para mover)", nome, n);
    updateInfo(b);
    renderFrame(1);
}

// ------------------------------------------------------------
// RAIOS DE LUZ NA IMAGEM (caixa "Mostrar a direcao da luz escolhida na imagem" da aba Luzes): raios de verdade, lancados
//   com a mesma interseccao do ray caster; cada reta vai da luz ate o primeiro objeto que a bloqueia.
//   lua = raios paralelos | farol = raios para todos os lados | lampiao = raios dentro do cone
// So desenha por cima da imagem; nao muda a imagem renderizada nem o arquivo salvo.
// ------------------------------------------------------------
// Ponto 3D -> pixel da imagem (a mesma geometria de Camera::rayForPixel, ao contrario).
static bool projetar(const Camera& c, const Vec3& p, double& pxl, double& pyl) {
    Vec3 q = p - c.eye;
    double xe = dot(q, c.u), ye = dot(q, c.v), t = -dot(q, c.w);      // t = profundidade na frente da camera
    double jx, jy;
    if (c.proj == PERSPECTIVE) {
        if (t < 1e-6) return false;                                   // atras da camera: nao aparece
        jx = xe * c.d / t; jy = ye * c.d / t;
    } else if (c.proj == ORTHOGRAPHIC) {
        jx = xe; jy = ye;
    } else {
        double a = c.obliqueAngle * PI / 180;
        jx = xe + t * c.obliqueScale * std::cos(a);
        jy = ye + t * c.obliqueScale * std::sin(a);
    }
    pxl = (jx - c.xmin) / (c.xmax - c.xmin) * IW - 0.5;
    pyl = (c.ymax - jy) / (c.ymax - c.ymin) * IH - 0.5;
    pxl = minOf(maxOf(pxl, -1e5), 1e5);
    pyl = minOf(maxOf(pyl, -1e5), 1e5);
    return true;
}

// Linha 3D com recorte no plano da camera: se uma ponta esta atras da camera, corta e desenha o resto.
static void linha3D(HDC dc, const Camera& c, Vec3 a, Vec3 b) {
    if (c.proj == PERSPECTIVE) {
        double ta = -dot(a - c.eye, c.w), tb = -dot(b - c.eye, c.w), perto = 0.05;
        if (ta < perto && tb < perto) return;
        if (ta < perto) a = a + (b - a) * ((perto - ta) / (tb - ta));
        else if (tb < perto) b = b + (a - b) * ((perto - tb) / (ta - tb));
    }
    double x1, y1, x2, y2;
    if (!projetar(c, a, x1, y1) || !projetar(c, b, x2, y2)) return;
    MoveToEx(dc, IMGX + (int)x1, IMGY + (int)y1, NULL);
    LineTo(dc, IMGX + (int)x2, IMGY + (int)y2);
}

static void rotulo3D(HDC dc, const Camera& c, const Vec3& p, const char* txt) {
    double x, y;
    if (projetar(c, p, x, y)) TextOutA(dc, IMGX + (int)x + 8, IMGY + (int)y - 18, txt, (int)std::strlen(txt));
}

// Lanca UM raio de luz de verdade: devolve ate onde ele chega (primeiro objeto que bloqueia a luz).
// Mesma regra da sombra: objetos com castsShadow = false (lampadas, lua...) e os da lista "semSombra" da luz nao bloqueiam.
static bool raioDaLuz(const Light& L, const Vec3& o, const Vec3& d, double maxT, double& tFim) {
    tFim = maxT;
    bool bateu = false;
    Ray r{o, d};
    for (const auto& up : gScene.objects) {
        const Object* ob = up.get();
        if (!ob->castsShadow) continue;
        if (std::find(L.semSombra.begin(), L.semSombra.end(), ob) != L.semSombra.end()) continue;
        Hit h;
        if (ob->intersect(r, h) && h.t > 1e-4 && h.t < tFim) { tFim = h.t; bateu = true; }
    }
    return bateu;
}

// Desenha o raio como uma reta do inicio ate onde bate (com um pontinho no ponto de impacto).
static void tracaRaio(HDC dc, const Camera& cam, const Light& L, const Vec3& o, const Vec3& d, double maxT, Vec3* fim = nullptr) {
    double t;
    bool bateu = raioDaLuz(L, o, d, maxT, t);
    Vec3 f = o + d * t;
    linha3D(dc, cam, o, f);
    if (bateu) {
        double x, y;
        if (projetar(cam, f, x, y)) {
            int cx = IMGX + (int)x, cy = IMGY + (int)y;
            MoveToEx(dc, cx - 2, cy, NULL); LineTo(dc, cx + 3, cy);
            MoveToEx(dc, cx, cy - 2, NULL); LineTo(dc, cx, cy + 3);
        }
    }
    if (fim) *fim = f;
}

// Desenha UMA reta: a direcao para onde a luz ESCOLHIDA na aba Luzes esta apontando.
//   lua (direcional): sai do centro da esfera "lua" e segue a direcao L.dir
//   lampiao (spot)  : sai da posicao e segue o eixo do cone (L.dir)
//   farol (pontual) : nao tem direcao (ilumina para todos os lados); a reta e so um exemplo (para frente e um pouco para baixo)
// A reta vai ate o primeiro objeto que bloqueia a luz (mesma regra da sombra), com um "+" no ponto de impacto.
static void desenhaLuzes(HDC dc, const Camera& cam) {
    SetBkMode(dc, TRANSPARENT);
    int s = (int)SendMessage(hLCombo, CB_GETCURSEL, 0, 0);
    if (s <= 0 || (size_t)(s - 1) >= gScene.lights.size()) {
        SetTextColor(dc, RGB(255, 255, 255));
        const char* msg = "Escolha Lua, Farol ou Lampiao na aba Luzes (Ambiente nao tem direcao)";
        TextOutA(dc, IMGX + 6, IMGY + 6, msg, (int)std::strlen(msg));
        return;
    }
    const Light& L = gScene.lights[s - 1];
    if (!L.enabled) {
        SetTextColor(dc, RGB(255, 255, 255));
        const char* msg = "Essa luz esta apagada (marque a caixinha ao lado da imagem)";
        TextOutA(dc, IMGX + 6, IMGY + 6, msg, (int)std::strlen(msg));
        return;
    }
    static const char* nomes[3] = {"Lua", "Farol", "Lampiao"};
    const char* nome = (s - 1) < 3 ? nomes[s - 1] : "Luz";
    Vec3 origem, dir = L.dir;
    COLORREF cor;
    if (L.type == Light::LIGHT_DIRECTIONAL) {
        cor = RGB(150, 200, 255);
        Vec3 c;
        if (!centroDe(achaObj("lua"), c)) c = kCentroCena - L.dir * 22.0;
        origem = c;
    } else if (L.type == Light::LIGHT_POINT) {
        cor = RGB(255, 235, 90);
        origem = L.pos;
        dir = normalize(Vec3(0.0, -0.29, 0.96));        // exemplo: para frente e um pouco para baixo (passa por cima da tampa da torre)
        const char* aviso = "Farol e pontual: ilumina para todos os lados (a reta e so um exemplo)";
        SetTextColor(dc, RGB(255, 255, 255));
        TextOutA(dc, IMGX + 6, IMGY + 6, aviso, (int)std::strlen(aviso));
    } else {
        cor = RGB(255, 165, 60);
        origem = L.pos;
    }
    HPEN pen = CreatePen(PS_SOLID, 2, cor);
    HGDIOBJ old = SelectObject(dc, pen);
    tracaRaio(dc, cam, L, origem, dir, L.type == Light::LIGHT_POINT ? 12.0 : 60.0);
    SetTextColor(dc, cor);
    rotulo3D(dc, cam, origem, nome);
    SelectObject(dc, old); DeleteObject(pen);
}

static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_CREATE:
        return 0;

    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(hwnd, &ps);
        StretchDIBits(dc, IMGX, IMGY, IW, IH, 0, 0, IW, IH, gPixels.data(), &gBmi, DIB_RGB_COLORS, SRCCOPY);
        if (gHasPick) {                                      // marca onde foi o clique
            HPEN pen = CreatePen(PS_SOLID, 2, RGB(255, 255, 0));
            HGDIOBJ old = SelectObject(dc, pen);
            int cx = IMGX + gPickX, cy = IMGY + gPickY;
            MoveToEx(dc, cx - 8, cy, NULL); LineTo(dc, cx + 9, cy);
            MoveToEx(dc, cx, cy - 8, NULL); LineTo(dc, cx, cy + 9);
            SelectObject(dc, old); DeleteObject(pen);
        }
        if (hShowL && SendMessage(hShowL, BM_GETCHECK, 0, 0) == BST_CHECKED) {   // luzes desenhadas por cima da imagem
            int sv = SaveDC(dc);
            IntersectClipRect(dc, IMGX, IMGY, IMGX + IW, IMGY + IH);             // nao desenha fora da imagem
            desenhaLuzes(dc, prepCamera());
            RestoreDC(dc, sv);
        }
        EndPaint(hwnd, &ps);
        return 0;
    }

    case WM_LBUTTONDOWN: {                                   // PICK: clique na imagem
        int px = LOWORD(lp) - IMGX, py = HIWORD(lp) - IMGY;
        if (px >= 0 && px < IW && py >= 0 && py < IH) {
            Camera cam = prepCamera();
            gSelObj = pickObject(gScene, cam, px, py, IW, IH);
            gHasPick = (gSelObj != nullptr);
            gPickX = px; gPickY = py;
            SetFocus(hwnd);                                  // teclado (setas) volta a valer para a camera
            updateInfo();
            renderFrame(1);
        }
        return 0;
    }

    case WM_TIMER:
        if (wp == ID_TIMER_PREV) { KillTimer(hwnd, ID_TIMER_PREV); renderFrame(2); }
        else if (wp == ID_TIMER_FULL) { KillTimer(hwnd, ID_TIMER_PREV); KillTimer(hwnd, ID_TIMER_FULL); renderFrame(1); }
        return 0;

    case WM_COMMAND: {
        int id = LOWORD(wp);
        if (id >= ID_PRESET && id < ID_PRESET + 8) {
            loadPreset(id - ID_PRESET);
            renderFrame(1);
        } else if (id >= ID_MOVE && id < ID_MOVE + 6) {
            double step = 0;
            if (!getNum(hEdStepMove, step) || !(step > 0 && step < 1e6)) {
                updateInfo("Passo de mover invalido:\ndigite um numero maior que 0.");
            } else if (!gSelObj) {
                updateInfo("Selecione um objeto: clique nele\nna imagem (pick).");
            } else {
                gPivObj = nullptr;
                static const double dv[6][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
                int k = id - ID_MOVE;
                gSelObj->apply(translation(Vec3(dv[k][0], dv[k][1], dv[k][2]) * step));   // TRANSLACAO (passo digitado)
                syncLights();
                gScene.updateBoxes();                    // objeto mudou de lugar: refaz as caixas da cena
                gHasPick = false;
                updateInfo();
                renderFrame(1);
            }
        } else if (id >= ID_ROT && id < ID_ROT + 6) {
            // ROTACAO do objeto selecionado: o passo digitado (graus) em torno de um eixo (X, Y ou Z do mundo) que passa
            // pelo PONTO DE REFERENCIA escolhido (base, centro ou ponto digitado). Matriz = T(ref) * R * T(-ref).
            Vec3 lo, hi;
            double passo = 0;
            if (!getNum(hEdStepRot, passo) || !(passo > 0 && passo < 1e6)) {
                updateInfo("Passo de girar invalido:\ndigite um numero maior que 0.");
            } else if (!gSelObj) {
                updateInfo("Selecione um objeto: clique nele\nna imagem (pick).");
            } else if (gSelObj->bounds(lo, hi)) {
                int k = id - ID_ROT;                       // 0,1 = X- X+ | 2,3 = Y- Y+ | 4,5 = Z- Z+
                double ang = (k % 2 == 0) ? -passo : passo;
                Mat4 R = (k < 2) ? rotationX(ang) : (k < 4) ? rotationY(ang) : rotationZ(ang);
                Vec3 ref;
                if (!refPointGiro(lo, hi, ref)) return 0;
                gSelObj->apply(around(R, ref));
                syncLights();
                gScene.updateBoxes();                      // objeto girou: refaz as caixas da cena
                gHasPick = false;
                updateInfo();
                renderFrame(1);
            }
        } else if (id == ID_CLEAR) {
            gSelObj = nullptr; gHasPick = false;
            updateInfo();
            renderFrame(1);
        } else if (id == ID_APPLY) {
            applyAdvanced();
        } else if (id >= ID_PROJ && id < ID_PROJ + 3) {      // troca o tipo de projecao na hora
            gCam.proj = (Projection)(id - ID_PROJ);
            syncAdvanced();
            renderFrame(1);
        } else if (id == ID_SAVE) {
            saveCurrent();
        } else if (id == ID_LOADOBJ) {
            loadObjFromDialog();
        } else if (id >= ID_CHK && id < ID_CHK + 4) {
            int k = id - ID_CHK;
            bool on = (SendMessage(hChk[k], BM_GETCHECK, 0, 0) == BST_CHECKED);
            if (k < 3) {
                if (k < (int)gScene.lights.size()) gScene.lights[k].enabled = on;
            } else if (!on && !gAmbOff) {                    // apaga a luz AMBIENTE (guarda o valor para religar)
                gAmbSave = gScene.ambient; gScene.ambient = Vec3(0, 0, 0); gAmbOff = true;
            } else if (on && gAmbOff) {
                gScene.ambient = gAmbSave; gAmbOff = false;
            }
            renderFrame(1);
        } else if (id == ID_SHOWL) {
            RECT r = {IMGX, IMGY, IMGX + IW, IMGY + IH};
            InvalidateRect(hMain, &r, FALSE);
        } else if (id >= ID_TAB && id < ID_TAB + 3) {
            showPanel(id - ID_TAB);
        } else if (id >= ID_OBJ && id < ID_OBJ + 6) {
            objectAction(id - ID_OBJ);
        } else if (id == ID_RESET) {
            resetAll();
        } else if (id == ID_MAT) {
            materialAction(0);
        } else if (id == ID_MAT + 1) {
            materialAction(1);
        } else if (id == ID_MAT + 3) {
            if (HIWORD(wp) == CBN_SELCHANGE) {                    // escolheu um objeto pelo nome
                int i = (int)SendMessage(hMatList, CB_GETCURSEL, 0, 0);
                if (i >= 0 && (size_t)i < gScene.objects.size()) {
                    gSelObj = gScene.objects[i].get(); gHasPick = false;
                    updateInfo();
                    renderFrame(1);
                }
            }
        } else if (id == ID_MAT + 5) {                            // "em graus": libera combo + angulo, trava os 6 fatores
            bool g = (SendMessage(hShDeg, BM_GETCHECK, 0, 0) == BST_CHECKED);
            EnableWindow(hShCombo, g); EnableWindow(hShAng, g);
            for (int k = 0; k < 6; k++) EnableWindow(hObjSh[k], !g);
        } else if (id == ID_MAT + 4) {
            gDestaque = (SendMessage(hMatDest, BM_GETCHECK, 0, 0) == BST_CHECKED);
            renderFrame(1);
        } else if (id == ID_LCOMBO) {
            if (HIWORD(wp) == CBN_SELCHANGE) {
                fillLightPanel();
                RECT r = {IMGX, IMGY, IMGX + IW, IMGY + IH};      // a reta acompanha a luz escolhida
                InvalidateRect(hMain, &r, FALSE);
            }
        } else if (id == ID_LAPPLY) {
            lightAction(0);
        } else if (id == ID_LHALF) {
            lightAction(1);
        } else if (id == ID_LDBL) {
            lightAction(2);
        }
        return 0;
    }

    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcA(hwnd, msg, wp, lp);
}

int WINAPI WinMain(HINSTANCE hInst, HINSTANCE, LPSTR, int nShow) {
    // as texturas sao procuradas na pasta do executavel
    char path[MAX_PATH];
    if (GetModuleFileNameA(NULL, path, MAX_PATH)) {
        char* slash = std::strrchr(path, '\\');
        if (slash) { *slash = 0; SetCurrentDirectoryA(path); }
    }
    okAreia = texAreia.loadBMP(findAsset("areia.bmp").c_str());
    okListras = texListras.loadBMP(findAsset("listras.bmp").c_str());
    okBola = texBola.loadBMP(findAsset("beach_ball.bmp").c_str());
    okRocha = texRocha.loadBMP(findAsset("Rock_1.bmp").c_str());
    if (!okAreia || !okListras)
        MessageBoxA(NULL, "Nao achei areia.bmp e/ou listras.bmp (nem na pasta do programa, nem em assets/).\nO chao e a torre ficarao sem textura.",
                    "Aviso", MB_OK | MB_ICONWARNING);

    buildScene(gScene);
    if (!okEstrela)
        MessageBoxA(NULL, "Nao achei estrela.obj (nem na pasta do programa, nem em assets/).\nA estrela-do-mar nao vai aparecer.",
                    "Aviso", MB_OK | MB_ICONWARNING);

    INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_BAR_CLASSES};
    InitCommonControlsEx(&icc);

    WNDCLASSA wc;
    std::memset(&wc, 0, sizeof(wc));
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
    wc.lpszClassName = "RayCasterFarol";
    RegisterClassA(&wc);

    int altura = 728;                                          // o painel Objeto ficou maior (material no fim)
    int telaH = GetSystemMetrics(SM_CYSCREEN);
    if (telaH - 110 < altura) altura = (telaH - 110 > 540) ? telaH - 110 : 540;   // telas baixas: nao passa da tela
    RECT rc = {0, 0, 1100, altura};      // 800 + 300: a 2a coluna e a camera avancada; 540: o quadro de info no alto cresceu
    DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    AdjustWindowRect(&rc, style, FALSE);
    hMain = CreateWindowExA(0, "RayCasterFarol", "Ray Caster - Farol na praia (clique na imagem para fazer o PICK)",
                            style, CW_USEDEFAULT, CW_USEDEFAULT, rc.right - rc.left, rc.bottom - rc.top,
                            NULL, NULL, hInst, NULL);

    std::memset(&gBmi, 0, sizeof(gBmi));
    gBmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    gBmi.bmiHeader.biWidth = IW;
    gBmi.bmiHeader.biHeight = -IH;               // negativo = linhas de cima para baixo
    gBmi.bmiHeader.biPlanes = 1;
    gBmi.bmiHeader.biBitCount = 32;
    gBmi.bmiHeader.biCompression = BI_RGB;

    createControls();
    loadPreset(0);
    updateInfo();
    ShowWindow(hMain, nShow);
    renderFrame(2);                                  // abre logo com a previa rapida...
    SetTimer(hMain, ID_TIMER_FULL, 1, NULL);         // ...e a imagem completa vem em seguida

    MSG m;
    while (GetMessageA(&m, NULL, 0, 0) > 0) {
        // Camera pelo teclado, so quando o foco NAO esta num campo de texto / lista
        if (m.message == WM_KEYDOWN) {
            char cls[16] = {0};
            GetClassNameA(GetFocus(), cls, sizeof(cls));
            bool typing = (lstrcmpiA(cls, "Edit") == 0 || lstrcmpiA(cls, "ComboBox") == 0);
            if (!typing && navCamera(m.wParam)) continue;
        }
        // Nos campos da camera avancada: ENTER aplica, TAB / SHIFT+TAB pula de campo
        if (m.message == WM_KEYDOWN && (m.wParam == VK_RETURN || m.wParam == VK_TAB)) {
            int idx = -1;
            for (int i = 0; i < nAdv; i++) if (m.hwnd == hAdv[i]) idx = i;
            if (idx >= 0) {
                if (m.wParam == VK_RETURN) {
                    applyAdvanced();
                } else {
                    int nx = (idx + ((GetKeyState(VK_SHIFT) & 0x8000) ? nAdv - 1 : 1)) % nAdv;
                    SetFocus(hAdv[nx]);
                    SendMessage(hAdv[nx], EM_SETSEL, 0, -1);
                }
                continue;
            }
        }
        TranslateMessage(&m);
        DispatchMessageA(&m);
    }
    return 0;
}
