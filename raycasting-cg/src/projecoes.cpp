// ============================================================
//  projecoes.cpp  (parte 6 de 6) - Luzes (spot, direcional), projeções (ortográfica,
//            oblíqua), zoom e pontos de fuga.  Gera 8 imagens de uma vez.
//
//  Arquivos usados (procurados na pasta atual, em assets/ ou ../assets/):
//     areia.bmp, listras.bmp, estrela.obj, WoodenBoat.obj, beach_ball.obj,
//     beach_ball.bmp, Rock_1.OBJ e Rock_1.bmp
//
//  Compilar:  g++ -O2 -std=c++11 -fopenmp projecoes.cpp -o projecoes
//             (o -fopenmp é opcional: só deixa o render mais rápido)
//  Rodar:     .\projecoes.exe
// ============================================================
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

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
    enum Type { POINT, SPOT, DIRECTIONAL } type = POINT;
    Vec3 pos, dir, color;
    double a = 1, b = 0, c = 0;              // atenuação 1/(a + b*d + c*d^2)  (pontual e spot)
    double innerCos = 1, outerCos = 0;       // cones do spot: dentro de inner = luz total, fora de outer = escuro
    std::vector<const Object*> semSombra;    // objetos que NÃO bloqueiam ESTA luz (ex.: o poste do próprio lampião)

    // PONTUAL: ilumina para todos os lados a partir de uma posição
    static Light point(Vec3 pos, Vec3 color, double a, double b, double c) {
        Light l; l.type = POINT; l.pos = pos; l.color = color; l.a = a; l.b = b; l.c = c; return l;
    }
    // SPOT: como a pontual, mas só dentro de um cone apontado para 'target'
    static Light spot(Vec3 pos, Vec3 target, Vec3 color, double innerDeg, double outerDeg,
                      double a, double b, double c) {
        Light l; l.type = SPOT; l.pos = pos; l.dir = normalize(target - pos); l.color = color;
        l.a = a; l.b = b; l.c = c;
        l.innerCos = std::cos(innerDeg * PI / 180); l.outerCos = std::cos(outerDeg * PI / 180);
        return l;
    }
    // DIRECIONAL: raios paralelos, como a luz da lua (sem posição, sem atenuação)
    static Light directional(Vec3 dirFromLight, Vec3 color) {
        Light l; l.type = DIRECTIONAL; l.dir = normalize(dirFromLight); l.color = color; return l;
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
        Vec3 L;                       // direção do ponto até a luz
        double dist, att = 1.0, spot = 1.0;

        if (light.type == Light::DIRECTIONAL) {
            L = -light.dir;           // todos os raios têm a mesma direção
            dist = INF;               // a luz está "infinitamente longe"
        } else {
            Vec3 toLight = light.pos - hit.point;
            dist = length(toLight);
            L = toLight * (1.0 / dist);
            att = 1.0 / (light.a + light.b * dist + light.c * dist * dist);

            if (light.type == Light::SPOT) {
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

// Renderiza a cena com uma câmera e grava o arquivo
void render(const Scene& scene, Camera cam, const char* file, int W, int H) {
    cam.updateBasis();
    std::vector<Vec3> image(W * H);
    #pragma omp parallel for schedule(dynamic)
    for (int j = 0; j < H; j++) {
        for (int i = 0; i < W; i++) {
            Ray ray = cam.rayForPixel(i, j, W, H);
            Hit hit;
            image[j * W + i] = trace(scene, ray, 2);
        }
    }
    saveBMP(file, image, W, H);
    std::printf("  gerada: %s\n", file);
}

// ------------------------------------------------------------
// 9) Programa principal
// ------------------------------------------------------------
int main() {
    const int W = 500, H = 500;

    // ---- Texturas (arquivos .bmp na mesma pasta do executável) ----
    Texture texAreia, texListras;
    bool okAreia = texAreia.loadBMP(findAsset("areia.bmp").c_str());
    bool okListras = texListras.loadBMP(findAsset("listras.bmp").c_str());
    Texture texBola;
    bool okBola = texBola.loadBMP(findAsset("beach_ball.bmp").c_str());
    Texture texRocha;
    bool okRocha = texRocha.loadBMP(findAsset("Rock_1.bmp").c_str());
    if (!okRocha)   std::printf("AVISO: nao achei Rock_1.bmp (a pedra ficara sem textura)\n");
    if (!okBola)    std::printf("AVISO: nao achei beach_ball.bmp (a bola ficara sem textura)\n");
    if (!okAreia)   std::printf("AVISO: nao achei areia.bmp (o chao ficara sem textura)\n");
    if (!okListras) std::printf("AVISO: nao achei listras.bmp (a torre ficara sem textura)\n");

    // ---- Materiais ----
    Material areia   {{0.30, 0.27, 0.20}, {0.76, 0.70, 0.50}, {0.05, 0.05, 0.05}, 4};
    Material torre   {{0.35, 0.35, 0.35}, {0.90, 0.90, 0.88}, {0.30, 0.30, 0.30}, 20};
    Material telhado {{0.30, 0.05, 0.05}, {0.75, 0.12, 0.10}, {0.50, 0.50, 0.50}, 40};
    Material lampada {{0.00, 0.00, 0.00}, {0.10, 0.10, 0.05}, {0.00, 0.00, 0.00}, 1, {1.0, 0.90, 0.45}};
    Material boia    {{0.30, 0.05, 0.05}, {0.90, 0.40, 0.10}, {0.90, 0.90, 0.90}, 60};
    Material madeira {{0.18, 0.10, 0.05}, {0.45, 0.28, 0.14}, {0.10, 0.10, 0.10}, 8};
    Material pedra   {{0.20, 0.20, 0.22}, {0.50, 0.50, 0.55}, {0.15, 0.15, 0.15}, 12};
    Material tecido  {{0.35, 0.28, 0.02}, {0.95, 0.75, 0.10}, {0.05, 0.05, 0.05}, 3};
    if (okAreia)   areia.tex = &texAreia;
    if (okListras) torre.tex = &texListras;

    Scene scene;

    // ESCALA DA CENA: 1 unidade ~ 2 metros. Os tamanhos foram escolhidos para ficarem
    //   coerentes entre si: farol ~12 m, posto de salva-vidas ~6 m (plataforma a ~2,5 m),
    //   lampião ~3,5 m, botes ~4,4 m, bola de praia ~70 cm, estrela-do-mar ~70 cm.

    // chão (plano finito com textura de areia)
    scene.add(new Plane("chao", {0, 0.5, 0}, {0, 1, 0}, {0.5, 0.4, 0.5}, {9.5, 0.6, 7.8}, areia));

    // MAR: plano um pouco abaixo da areia, na frente da praia (z de 7.8 a 9.5).
    //   Ele passa também por baixo da areia, para não sobrar fresta entre os dois.
    //   kr = 0.55 -> reflete o farol, o lampião, o barco e o brilho das luzes.
    Material agua {{0.02, 0.05, 0.10}, {0.05, 0.16, 0.28}, {0.90, 0.90, 0.90}, 120};
    agua.kr = 0.55;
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
    Material vermelhoSV {{0.30, 0.05, 0.04}, {0.85, 0.12, 0.10}, {0.35, 0.35, 0.35}, 25};
    Material amareloSV  {{0.32, 0.26, 0.04}, {0.95, 0.78, 0.12}, {0.30, 0.30, 0.30}, 20};
    Material brancoSV   {{0.30, 0.30, 0.30}, {0.92, 0.92, 0.90}, {0.20, 0.20, 0.20}, 15};
    Material vidro      {{0.02, 0.03, 0.06}, {0.06, 0.10, 0.18}, {0.90, 0.90, 0.90}, 90};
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
    Material plasticoBola {{0.30, 0.30, 0.30}, {0.90, 0.90, 0.90}, {0.60, 0.60, 0.60}, 50};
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
    Material pedraTex = pedra;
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
    Material coral {{0.30, 0.12, 0.08}, {0.95, 0.45, 0.30}, {0.25, 0.25, 0.25}, 10};
    Mesh* estrela = scene.add(new Mesh("estrela_do_mar", coral));
    int nTri = loadOBJ(*estrela, findAsset("estrela.obj").c_str(), 0.35);
    if (nTri > 0) {
        estrela->apply(rotationY(20));
        estrela->apply(translation({8.6, 0.5, 6.4}));
        std::printf("Modelo estrela.obj carregado: %d triangulos\n", nTri);
    } else {
        std::printf("AVISO: nao achei estrela.obj (a estrela-do-mar nao aparece)\n");
    }

    // LUA: esfera que brilha sozinha (emissão), no céu ATRÁS DA CÂMERA (ainda no 1º octante).
    //   Ela fica na direção (0.45, 0.65, 0.62) a partir do centro da cena, a 22 unidades,
    //   e a luz DIRECIONAL abaixo é calculada a partir da posição dela: as sombras e os
    //   brilhos vêm da lua. Ela não aparece nas vistas prontas; para vê-la, vire a câmera
    //   na interface (ex.: Eye = (5, 3, 4) e At = (13, 12, 16)).
    Vec3 centroCena(5.0, 0.5, 5.0);
    Vec3 posLua = centroCena + normalize(Vec3(0.45, 0.65, 0.62)) * 22.0;
    Material luaMat {{0, 0, 0}, {0.05, 0.05, 0.05}, {0, 0, 0}, 1, {0.92, 0.93, 0.85}};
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
    checkFirstOctant(scene);

    // ---------------- CÂMERAS ----------------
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

    render(scene, persp,   "01_perspectiva.bmp",      W, H);
    render(scene, zoomOut, "02_zoom_out.bmp",         W, H);
    render(scene, zoomIn,  "03_zoom_in.bmp",          W, H);
    render(scene, vp1,     "04_um_ponto_de_fuga.bmp", W, H);
    render(scene, vp2,     "05_dois_pontos_de_fuga.bmp", W, H);
    render(scene, vp3,     "06_tres_pontos_de_fuga.bmp", W, H);
    render(scene, ortho,   "07_ortografica.bmp",      W, H);
    render(scene, obliq,   "08_obliqua.bmp",          W, H);

    std::printf("Pronto! 8 imagens %dx%d geradas.\n", W, H);
    return 0;
}
