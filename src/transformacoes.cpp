// ============================================================
//  transformacoes.cpp  (parte 4 de 6) - Transformações (matrizes 4x4), quatérnios e TEXTURAS
//
//  Arquivos usados (procurados na pasta atual, em assets/ ou ../assets/):
//     areia.bmp   e   listras.bmp
//
//  Compilar:  g++ -O2 -std=c++11 transformacoes.cpp -o transformacoes
//  Rodar:     .\transformacoes.exe     (gera saida.bmp)
// ============================================================
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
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
// 3) Câmera
// ------------------------------------------------------------
struct Camera {
    Vec3 eye{5, 6.5, 15.5}, at{5, 2.6, 4.5}, up{0, 1, 0};
    double d = 5.0;
    double xmin = -2.6, xmax = 2.6, ymin = -2.6, ymax = 2.6;
    Vec3 u, v, w;

    void updateBasis() {
        w = normalize(eye - at);
        u = normalize(cross(up, w));
        v = cross(w, u);
    }
    Ray rayForPixel(int i, int j, int W, int H) const {
        double px = xmin + (i + 0.5) * (xmax - xmin) / W;
        double py = ymax - (j + 0.5) * (ymax - ymin) / H;
        return {eye, normalize(u * px + v * py - w * d)};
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
    virtual ~Object() {}

    // Aplica uma nova transformação POR CIMA das já feitas
    void apply(const Mat4& A) { M = A * M; Minv = M.inverse(); }

    bool intersect(const Ray& r, Hit& h) const {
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
struct Triangle { Vec3 v0, v1, v2; };

struct Mesh : Object {
    std::vector<Triangle> tris;
    Vec3 lo{INF, INF, INF}, hi{-INF, -INF, -INF};

    Mesh(std::string nm, Material m) { name = nm; mat = m; }
    void addTriangle(Vec3 a, Vec3 b, Vec3 c) { tris.push_back({a, b, c}); updateBox(); }
    void addQuad(Vec3 a, Vec3 b, Vec3 c, Vec3 d) { tris.push_back({a, b, c}); tris.push_back({a, c, d}); updateBox(); }
    void updateBox() {
        lo = Vec3(INF, INF, INF); hi = Vec3(-INF, -INF, -INF);
        for (const Triangle& t : tris) {
            const Vec3* vs[3] = {&t.v0, &t.v1, &t.v2};
            for (int i = 0; i < 3; i++) {
                lo = Vec3(minOf(lo.x, vs[i]->x), minOf(lo.y, vs[i]->y), minOf(lo.z, vs[i]->z));
                hi = Vec3(maxOf(hi.x, vs[i]->x), maxOf(hi.y, vs[i]->y), maxOf(hi.z, vs[i]->z));
            }
        }
    }
    bool hitsBox(const Ray& r) const {
        double t0 = EPS, t1 = INF;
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
    bool intersectLocal(const Ray& r, Hit& hit) const override {
        if (!hitsBox(r)) return false;
        double best = INF;
        const Triangle* bestTri = nullptr;
        for (const Triangle& tr : tris) {             // Möller–Trumbore
            Vec3 e1 = tr.v1 - tr.v0, e2 = tr.v2 - tr.v0;
            Vec3 p = cross(r.dir, e2);
            double det = dot(e1, p);
            if (std::fabs(det) < 1e-12) continue;
            double inv = 1.0 / det;
            Vec3 s = r.origin - tr.v0;
            double u = dot(s, p) * inv;
            if (u < 0 || u > 1) continue;
            Vec3 q = cross(s, e1);
            double v = dot(r.dir, q) * inv;
            if (v < 0 || u + v > 1) continue;
            double t = dot(e2, q) * inv;
            if (t > EPS && t < best) { best = t; bestTri = &tr; }
        }
        if (!bestTri) return false;
        hit.t = best; hit.point = r.at(best);
        hit.normal = normalize(cross(bestTri->v1 - bestTri->v0, bestTri->v2 - bestTri->v0));
        return true;
    }
    bool localBounds(Vec3& l, Vec3& h) const override { l = lo; h = hi; return !tris.empty(); }
};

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
struct PointLight {
    Vec3 pos, color;
    double a = 1.0, b = 0.0, c = 0.01;
};

struct Scene {
    std::vector<std::unique_ptr<Object>> objects;
    std::vector<PointLight> lights;
    Vec3 ambient{0.25, 0.25, 0.30};
    Vec3 background{0.03, 0.03, 0.08};

    template <class T> T* add(T* o) { objects.emplace_back(o); return o; }
};

bool closestHit(const Scene& s, const Ray& r, Hit& best) {
    bool found = false;
    for (const auto& o : s.objects) {
        Hit h;
        if (o->intersect(r, h) && h.t < best.t) { best = h; found = true; }
    }
    return found;
}

bool inShadow(const Scene& s, const Ray& toLight, double distToLight) {
    for (const auto& o : s.objects) {
        Hit h;
        if (o->intersect(toLight, h) && h.t < distToLight) return true;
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

    for (const PointLight& light : s.lights) {
        Vec3 toLight = light.pos - hit.point;
        double dist = length(toLight);
        Vec3 L = toLight * (1.0 / dist);

        Ray shadowRay{hit.point + N * EPS, L};
        if (inShadow(s, shadowRay, dist)) continue;

        double att = 1.0 / (light.a + light.b * dist + light.c * dist * dist);
        double nl = dot(N, L);
        if (nl <= 0) continue;
        Vec3 diffuse = kd * nl;
        Vec3 R = reflect(-L, N);
        double rv = dot(R, V);
        Vec3 specular = (rv > 0) ? m.ks * std::pow(rv, m.shininess) : Vec3(0, 0, 0);
        color += (diffuse + specular) * light.color * att;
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

// ------------------------------------------------------------
// 9) Programa principal
// ------------------------------------------------------------
int main() {
    const int W = 500, H = 500;

    // ---- Texturas (arquivos .bmp na mesma pasta do executável) ----
    Texture texAreia, texListras;
    bool okAreia = texAreia.loadBMP(findAsset("areia.bmp").c_str());
    bool okListras = texListras.loadBMP(findAsset("listras.bmp").c_str());
    if (!okAreia)   std::printf("AVISO: nao achei areia.bmp (o chao ficara sem textura)\n");
    if (!okListras) std::printf("AVISO: nao achei listras.bmp (a torre ficara sem textura)\n");

    // ---- Materiais ----
    Material areia   {{0.30, 0.27, 0.20}, {0.76, 0.70, 0.50}, {0.05, 0.05, 0.05}, 4};
    Material torre   {{0.35, 0.35, 0.35}, {0.90, 0.90, 0.88}, {0.30, 0.30, 0.30}, 20};
    Material telhado {{0.30, 0.05, 0.05}, {0.75, 0.12, 0.10}, {0.50, 0.50, 0.50}, 40};
    Material lampada {{0.00, 0.00, 0.00}, {0.10, 0.10, 0.05}, {0.00, 0.00, 0.00}, 1, {1.0, 0.90, 0.45}};
    Material tijolo  {{0.25, 0.10, 0.07}, {0.65, 0.28, 0.20}, {0.05, 0.05, 0.05}, 5};
    Material boia    {{0.30, 0.05, 0.05}, {0.90, 0.40, 0.10}, {0.90, 0.90, 0.90}, 60};
    Material madeira {{0.18, 0.10, 0.05}, {0.45, 0.28, 0.14}, {0.10, 0.10, 0.10}, 8};
    Material pedra   {{0.20, 0.20, 0.22}, {0.50, 0.50, 0.55}, {0.15, 0.15, 0.15}, 12};
    Material tecido  {{0.35, 0.28, 0.02}, {0.95, 0.75, 0.10}, {0.05, 0.05, 0.05}, 3};
    Material velaMat {{0.35, 0.35, 0.33}, {0.95, 0.95, 0.90}, {0.05, 0.05, 0.05}, 3};
    if (okAreia)   areia.tex = &texAreia;
    if (okListras) torre.tex = &texListras;

    Scene scene;

    // chão (plano finito com textura de areia)
    scene.add(new Plane("chao", {0, 0.5, 0}, {0, 1, 0}, {0.5, 0.4, 0.5}, {9.5, 0.6, 9.5}, areia));

    // farol: cilindro (com listras) + varanda + lâmpada (esfera) + telhado (cone)
    scene.add(new Cylinder("torre", {7, 0.5, 3.5}, {0, 1, 0}, 4.0, 0.7, torre));
    scene.add(new Cylinder("varanda", {7, 4.5, 3.5}, {0, 1, 0}, 0.2, 1.0, telhado));
    scene.add(new Sphere("lampada", {7, 5.0, 3.5}, 0.45, lampada));
    scene.add(new Cone("telhado_farol", {7, 5.4, 3.5}, {0, 1, 0}, 1.1, 0.9, telhado));

    // CASINHA (malha) - modelada em volta da ORIGEM, depois:
    //   1) rotação de 15° em torno do eixo Y   2) TRANSLAÇÃO até o lugar final
    Mesh* casa = scene.add(new Mesh("casinha", tijolo));
    addBox(*casa, {-1.1, 0.0, -1.0}, {1.1, 1.4, 1.0});
    addPyramid(*casa, {-1.3, 1.4, -1.2}, {1.3, 1.4, 1.2}, 1.0);
    casa->apply(rotationY(15));
    casa->apply(translation({3.1, 0.5, 6.0}));

    // BARCO (malha) - rotação em torno de um EIXO ARBITRÁRIO com QUATÉRNIO, depois translação
    Mesh* barco = scene.add(new Mesh("barco", madeira));
    addBox(*barco, {-1.2, 0.0, -0.5}, {0.8, 0.45, 0.5});     // casco (parte reta)
    barco->addQuad({0.8, 0.0, -0.5}, {0.8, 0.45, -0.5}, {1.6, 0.45, 0.0}, {1.6, 0.0, 0.0});   // proa, lado 1
    barco->addQuad({0.8, 0.0, 0.5}, {0.8, 0.45, 0.5}, {1.6, 0.45, 0.0}, {1.6, 0.0, 0.0});     // proa, lado 2
    barco->addTriangle({0.8, 0.45, -0.5}, {0.8, 0.45, 0.5}, {1.6, 0.45, 0.0});                // proa, convés
    barco->addTriangle({0.8, 0.0, -0.5}, {0.8, 0.0, 0.5}, {1.6, 0.0, 0.0});                   // proa, fundo
    addBox(*barco, {-0.9, 0.45, -0.3}, {-0.2, 0.95, 0.3});   // cabine
    addBox(*barco, {-0.04, 0.45, -0.04}, {0.04, 2.3, 0.04}); // mastro
    Mesh* vela = scene.add(new Mesh("vela", velaMat));       // vela triangular (outro material)
    vela->addTriangle({0.06, 0.8, 0.0}, {0.06, 2.2, 0.0}, {1.2, 0.8, 0.0});
    Quat q = Quat::fromAxisAngle({1.0, 0.3, 0.2}, 14);       // eixo (1, 0.3, 0.2), 14 graus
    Mat4 giraBarco = q.toMatrix(), levaBarco = translation({2.4, 0.65, 8.5});
    barco->apply(giraBarco); barco->apply(levaBarco);        // a vela recebe as MESMAS transformações
    vela->apply(giraBarco);  vela->apply(levaBarco);

    // BOIA e sua cópia ESPELHADA em relação a um plano oblíquo (normal (1,0,0.3))
    scene.add(new Sphere("boia", {5.6, 1.0, 6.5}, 0.5, boia));
    Sphere* boia2 = scene.add(new Sphere("boia_espelhada", {5.6, 1.0, 6.5}, 0.5, boia));
    boia2->apply(mirrorPlane({6.9, 0.5, 6.5}, {1, 0, 0.3}));

    // PEDRA: esfera ESCALADA (vira elipsoide) e girada em torno de Z
    Vec3 cp(8.5, 0.75, 5.0);
    Sphere* rocha = scene.add(new Sphere("pedra", cp, 0.8, pedra));
    rocha->apply(around(scaling({1.1, 0.5, 1.0}), cp));
    rocha->apply(around(rotationZ(20), cp));

    // MASTRO + BANDEIRA: a bandeira recebe CISALHAMENTO; depois os dois são inclinados juntos (rotação em X)
    Cylinder* mastro = scene.add(new Cylinder("mastro", {5.0, 0.5, 2.6}, {0, 1, 0}, 3.2, 0.05, madeira));
    Mesh* bandeira = scene.add(new Mesh("bandeira", tecido));
    bandeira->addQuad({5.05, 2.7, 2.6}, {6.15, 2.7, 2.6}, {6.15, 3.4, 2.6}, {5.05, 3.4, 2.6});
    // Cisalhamento ancorado no mastro (x = 5.05): quanto mais longe do mastro, mais a bandeira
    //   cai (y' = y - 0.30*dx)  e vai para trás (z' = z - 0.35*dx).  A borda do mastro fica parada.
    bandeira->apply(around(shearing(0, 0, -0.30, 0, -0.35, 0), {5.05, 0, 2.6}));
    Mat4 inclina = around(rotationX(-6), {5.0, 0.5, 2.6});
    mastro->apply(inclina);
    bandeira->apply(inclina);

    // luz pontual
    PointLight sol;
    sol.pos = {10.0, 9.0, 14.0};
    sol.color = {1.0, 0.95, 0.85};
    sol.c = 0.004;
    scene.lights.push_back(sol);

    checkFirstOctant(scene);

    Camera cam;
    cam.updateBasis();
    std::vector<Vec3> image(W * H);

    #pragma omp parallel for schedule(dynamic)
    for (int j = 0; j < H; j++) {
        for (int i = 0; i < W; i++) {
            Ray ray = cam.rayForPixel(i, j, W, H);
            Hit hit;
            if (closestHit(scene, ray, hit)) image[j * W + i] = shade(scene, ray, hit);
            else image[j * W + i] = scene.background;
        }
    }

    saveBMP("saida.bmp", image, W, H);
    std::printf("Pronto! Imagem %dx%d salva em saida.bmp\n", W, H);
    return 0;
}
