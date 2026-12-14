// ============================================================
//  objetos.cpp  (parte 3 de 6) - Cilindro, Cone e Malha de triângulos
//  Compilar:  g++ -O2 -std=c++11 objetos.cpp -o objetos
//  Rodar:     .\objetos.exe     (gera saida.bmp)
// ============================================================
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

const double INF = std::numeric_limits<double>::infinity();
const double EPS = 1e-4;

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
// 2) Câmera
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
// 3) Material. Novidade: ke = luz que o próprio objeto emite
//    (usado na lâmpada do farol, que "brilha" sozinha)
// ------------------------------------------------------------
struct Material {
    Vec3 ka, kd, ks;
    double shininess;
    Vec3 ke;
    Material() : shininess(1) {}
    Material(Vec3 ka, Vec3 kd, Vec3 ks, double sh, Vec3 ke = Vec3(0, 0, 0))
        : ka(ka), kd(kd), ks(ks), shininess(sh), ke(ke) {}
};

// ------------------------------------------------------------
// 4) Objetos
// ------------------------------------------------------------
struct Object;
struct Hit {
    double t = INF;
    Vec3 point, normal;
    const Object* obj = nullptr;
};

struct Object {
    std::string name;
    Material mat;
    virtual ~Object() {}
    virtual bool intersect(const Ray& r, Hit& h) const = 0;
    // caixa que envolve o objeto (usada só para conferir o 1º octante)
    virtual bool bounds(Vec3& lo, Vec3& hi) const { return false; }
};

// ---------- Esfera ----------
struct Sphere : Object {
    Vec3 center;
    double radius;
    Sphere(std::string n, Vec3 c, double r, Material m) { name = n; center = c; radius = r; mat = m; }

    bool intersect(const Ray& r, Hit& h) const override {
        Vec3 oc = r.origin - center;
        double b = dot(oc, r.dir);
        double c = dot(oc, oc) - radius * radius;
        double disc = b * b - c;
        if (disc < 0) return false;
        double s = std::sqrt(disc);
        double t = -b - s;
        if (t < EPS) t = -b + s;
        if (t < EPS) return false;
        h.t = t; h.point = r.at(t);
        h.normal = normalize(h.point - center); h.obj = this;
        return true;
    }
    bool bounds(Vec3& lo, Vec3& hi) const override {
        lo = center - Vec3(radius, radius, radius);
        hi = center + Vec3(radius, radius, radius);
        return true;
    }
};

// ---------- Plano (finito) ----------
struct Plane : Object {
    Vec3 p0, n;
    Vec3 bmin{-INF, -INF, -INF}, bmax{INF, INF, INF};
    Plane(std::string nm, Vec3 p, Vec3 normal, Vec3 lo, Vec3 hi, Material m) {
        name = nm; p0 = p; n = normalize(normal); bmin = lo; bmax = hi; mat = m;
    }
    bool intersect(const Ray& r, Hit& h) const override {
        double denom = dot(n, r.dir);
        if (std::fabs(denom) < 1e-9) return false;
        double t = dot(n, p0 - r.origin) / denom;
        if (t < EPS) return false;
        Vec3 p = r.at(t);
        if (p.x < bmin.x || p.x > bmax.x || p.y < bmin.y || p.y > bmax.y ||
            p.z < bmin.z || p.z > bmax.z) return false;
        h.t = t; h.point = p; h.normal = n; h.obj = this;
        return true;
    }
    bool bounds(Vec3& lo, Vec3& hi) const override { lo = bmin; hi = bmax; return true; }
};

// Meia-extensão (em x,y,z) de um disco de raio R com normal n.
// Usado para calcular a caixa que envolve cilindros e cones inclinados.
Vec3 discExtent(const Vec3& n, double R) {
    return Vec3(R * std::sqrt(maxOf(0.0, 1 - n.x * n.x)),
                R * std::sqrt(maxOf(0.0, 1 - n.y * n.y)),
                R * std::sqrt(maxOf(0.0, 1 - n.z * n.z)));
}

// ---------- Cilindro (eixo qualquer) ----------
//  base  = centro da tampa de baixo, axis = direção do eixo (unitária),
//  H = altura, R = raio.   Tem tampa embaixo e em cima.
struct Cylinder : Object {
    Vec3 base, axis;
    double H, R;
    Cylinder(std::string nm, Vec3 b, Vec3 ax, double h, double r, Material m) {
        name = nm; base = b; axis = normalize(ax); H = h; R = r; mat = m;
    }

    bool intersect(const Ray& r, Hit& hit) const override {
        double best = INF;
        Vec3 bestN;

        // --- parede lateral: só a parte do raio perpendicular ao eixo importa ---
        Vec3 w = r.origin - base;
        double dd = dot(r.dir, axis), wd = dot(w, axis);
        Vec3 Dp = r.dir - axis * dd;          // direção sem a componente no eixo
        Vec3 Wp = w - axis * wd;
        double a = dot(Dp, Dp), b = 2 * dot(Dp, Wp), c = dot(Wp, Wp) - R * R;
        if (a > 1e-12) {
            double disc = b * b - 4 * a * c;
            if (disc >= 0) {
                double s = std::sqrt(disc);
                double ts[2] = {(-b - s) / (2 * a), (-b + s) / (2 * a)};
                for (int k = 0; k < 2; k++) {
                    double t = ts[k];
                    if (t > EPS && t < best) {
                        double height = wd + t * dd;              // altura do ponto no eixo
                        if (height >= 0 && height <= H) { best = t; bestN = normalize(Wp + Dp * t); }
                    }
                }
            }
        }
        // --- tampas: dois discos ---
        for (int k = 0; k < 2; k++) {
            Vec3 center = (k == 0) ? base : base + axis * H;
            Vec3 n = (k == 0) ? -axis : axis;
            double denom = dot(n, r.dir);
            if (std::fabs(denom) < 1e-12) continue;
            double t = dot(n, center - r.origin) / denom;
            if (t > EPS && t < best) {
                Vec3 d = r.at(t) - center;
                if (dot(d, d) <= R * R) { best = t; bestN = n; }
            }
        }
        if (best == INF) return false;
        hit.t = best; hit.point = r.at(best); hit.normal = bestN; hit.obj = this;
        return true;
    }
    bool bounds(Vec3& lo, Vec3& hi) const override {
        Vec3 e = discExtent(axis, R), top = base + axis * H;
        lo = Vec3(minOf(base.x, top.x) - e.x, minOf(base.y, top.y) - e.y, minOf(base.z, top.z) - e.z);
        hi = Vec3(maxOf(base.x, top.x) + e.x, maxOf(base.y, top.y) + e.y, maxOf(base.z, top.z) + e.z);
        return true;
    }
};

// ---------- Cone (eixo qualquer) ----------
//  base = centro do círculo da base, axis = direção da base para a PONTA,
//  H = altura, R = raio da base.
struct Cone : Object {
    Vec3 base, axis;
    double H, R;
    Cone(std::string nm, Vec3 b, Vec3 ax, double h, double r, Material m) {
        name = nm; base = b; axis = normalize(ax); H = h; R = r; mat = m;
    }

    bool intersect(const Ray& r, Hit& hit) const override {
        double best = INF;
        Vec3 bestN;
        Vec3 apex = base + axis * H;
        Vec3 a = -axis;                                // aponta da ponta para a base
        double k = (H * H) / (H * H + R * R);          // cos^2 do ângulo de abertura

        // Superfície: ((p-ponta)·a)^2 = k * |p-ponta|^2   -> equação do 2º grau em t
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
                        double hh = va + t * da;                   // distância da ponta ao longo do eixo
                        if (hh >= 0 && hh <= H) {                  // descarta o "cone espelhado" e o que passa da base
                            Vec3 q = v + r.dir * t;
                            best = t;
                            bestN = normalize(q * k - a * dot(q, a));
                        }
                    }
                }
            }
        }
        // --- tampa da base (disco) ---
        double denom = dot(a, r.dir);
        if (std::fabs(denom) > 1e-12) {
            double t = dot(a, base - r.origin) / denom;
            if (t > EPS && t < best) {
                Vec3 d = r.at(t) - base;
                if (dot(d, d) <= R * R) { best = t; bestN = a; }
            }
        }
        if (best == INF) return false;
        hit.t = best; hit.point = r.at(best); hit.normal = bestN; hit.obj = this;
        return true;
    }
    bool bounds(Vec3& lo, Vec3& hi) const override {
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
    Vec3 lo{INF, INF, INF}, hi{-INF, -INF, -INF};   // caixa que envolve a malha

    Mesh(std::string nm, Material m) { name = nm; mat = m; }

    void addTriangle(Vec3 a, Vec3 b, Vec3 c) { tris.push_back({a, b, c}); updateBox(); }
    void addQuad(Vec3 a, Vec3 b, Vec3 c, Vec3 d) {   // 4 pontos em ordem -> 2 triângulos
        tris.push_back({a, b, c}); tris.push_back({a, c, d}); updateBox();
    }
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

    // O raio acerta a caixa que envolve a malha? (teste rápido para descartar a maioria dos raios)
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

    bool intersect(const Ray& r, Hit& hit) const override {
        if (!hitsBox(r)) return false;
        double best = INF;
        const Triangle* bestTri = nullptr;
        for (const Triangle& tr : tris) {
            // Algoritmo de Möller–Trumbore
            Vec3 e1 = tr.v1 - tr.v0, e2 = tr.v2 - tr.v0;
            Vec3 p = cross(r.dir, e2);
            double det = dot(e1, p);
            if (std::fabs(det) < 1e-12) continue;          // raio paralelo ao triângulo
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
        hit.t = best; hit.point = r.at(best); hit.obj = this;
        hit.normal = normalize(cross(bestTri->v1 - bestTri->v0, bestTri->v2 - bestTri->v0));
        return true;
    }
    bool bounds(Vec3& l, Vec3& h) const override { l = lo; h = hi; return !tris.empty(); }
};

// ---- geradores de malha (montam a malha "na mão", sem arquivos externos) ----
void addBox(Mesh& m, Vec3 a, Vec3 b) {            // caixa alinhada aos eixos de a até b
    Vec3 p[8] = {{a.x, a.y, a.z}, {b.x, a.y, a.z}, {b.x, b.y, a.z}, {a.x, b.y, a.z},
                 {a.x, a.y, b.z}, {b.x, a.y, b.z}, {b.x, b.y, b.z}, {a.x, b.y, b.z}};
    m.addQuad(p[0], p[1], p[2], p[3]);   // trás
    m.addQuad(p[4], p[5], p[6], p[7]);   // frente
    m.addQuad(p[0], p[1], p[5], p[4]);   // baixo
    m.addQuad(p[3], p[2], p[6], p[7]);   // cima
    m.addQuad(p[0], p[3], p[7], p[4]);   // esquerda
    m.addQuad(p[1], p[2], p[6], p[5]);   // direita
}
void addPyramid(Mesh& m, Vec3 a, Vec3 b, double height) {   // base retangular em y=a.y
    Vec3 c0(a.x, a.y, a.z), c1(b.x, a.y, a.z), c2(b.x, a.y, b.z), c3(a.x, a.y, b.z);
    Vec3 top((a.x + b.x) / 2, a.y + height, (a.z + b.z) / 2);
    m.addTriangle(c0, c1, top); m.addTriangle(c1, c2, top);
    m.addTriangle(c2, c3, top); m.addTriangle(c3, c0, top);
    m.addQuad(c0, c1, c2, c3);
}

// ------------------------------------------------------------
// 5) Luzes, cena, sombra e Phong (iguais a iluminacao.cpp, + emissão)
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

    Vec3 color = m.ke + m.ka * s.ambient;             // emissão + ambiente

    for (const PointLight& light : s.lights) {
        Vec3 toLight = light.pos - hit.point;
        double dist = length(toLight);
        Vec3 L = toLight * (1.0 / dist);

        Ray shadowRay{hit.point + N * EPS, L};
        if (inShadow(s, shadowRay, dist)) continue;

        double att = 1.0 / (light.a + light.b * dist + light.c * dist * dist);
        double nl = dot(N, L);
        if (nl <= 0) continue;
        Vec3 diffuse = m.kd * nl;
        Vec3 R = reflect(-L, N);
        double rv = dot(R, V);
        Vec3 specular = (rv > 0) ? m.ks * std::pow(rv, m.shininess) : Vec3(0, 0, 0);
        color += (diffuse + specular) * light.color * att;
    }
    return color;
}

// ------------------------------------------------------------
// 6) Confere o requisito 1.2 (1º octante): todos os objetos com x,y,z > 0
// ------------------------------------------------------------
void checkFirstOctant(const Scene& s) {
    bool ok = true;
    for (const auto& o : s.objects) {
        Vec3 lo, hi;
        if (!o->bounds(lo, hi)) continue;
        if (lo.x <= 0 || lo.y <= 0 || lo.z <= 0) {
            std::printf("AVISO: '%s' sai do 1o octante (min = %.2f, %.2f, %.2f)\n",
                        o->name.c_str(), lo.x, lo.y, lo.z);
            ok = false;
        }
    }
    if (ok) std::printf("OK: todos os objetos estao no 1o octante.\n");
}

// ------------------------------------------------------------
// 7) Gravar BMP
// ------------------------------------------------------------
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
// 8) Programa principal: monta o farol (prévia, sem transformações ainda)
// ------------------------------------------------------------
int main() {
    const int W = 500, H = 500;

    // ---- Materiais ----
    Material areia  {{0.30, 0.27, 0.20}, {0.76, 0.70, 0.50}, {0.05, 0.05, 0.05}, 4};
    Material torre  {{0.35, 0.35, 0.35}, {0.90, 0.90, 0.88}, {0.30, 0.30, 0.30}, 20};
    Material telhado{{0.30, 0.05, 0.05}, {0.75, 0.12, 0.10}, {0.50, 0.50, 0.50}, 40};
    Material lampada{{0.00, 0.00, 0.00}, {0.10, 0.10, 0.05}, {0.00, 0.00, 0.00}, 1, {1.0, 0.90, 0.45}};
    Material tijolo {{0.25, 0.10, 0.07}, {0.65, 0.28, 0.20}, {0.05, 0.05, 0.05}, 5};
    Material boia   {{0.30, 0.05, 0.05}, {0.90, 0.40, 0.10}, {0.90, 0.90, 0.90}, 60};

    Scene scene;
    // chão de areia (finito, y = 0.5)
    scene.objects.emplace_back(new Plane("chao", {0, 0.5, 0}, {0, 1, 0},
                                         {0.5, 0.4, 0.5}, {9.5, 0.6, 9.5}, areia));
    // CILINDRO: corpo da torre (base em y=0.5, altura 4)
    scene.objects.emplace_back(new Cylinder("torre", {7, 0.5, 3.5}, {0, 1, 0}, 4.0, 0.7, torre));
    // CILINDRO: varanda no topo (mais larga e baixinha)
    scene.objects.emplace_back(new Cylinder("varanda", {7, 4.5, 3.5}, {0, 1, 0}, 0.2, 1.0, telhado));
    // ESFERA: lâmpada que emite luz
    scene.objects.emplace_back(new Sphere("lampada", {7, 5.0, 3.5}, 0.45, lampada));
    // CONE: telhado do farol
    scene.objects.emplace_back(new Cone("telhado_farol", {7, 5.4, 3.5}, {0, 1, 0}, 1.1, 0.9, telhado));
    // ESFERA: boia na areia
    scene.objects.emplace_back(new Sphere("boia", {5.6, 1.0, 6.5}, 0.5, boia));

    // MALHA: casinha do faroleiro (caixa + telhado em pirâmide)
    Mesh* casa = new Mesh("casinha", tijolo);
    addBox(*casa, {2.0, 0.5, 5.0}, {4.2, 1.9, 7.0});
    addPyramid(*casa, {1.8, 1.9, 4.8}, {4.4, 1.9, 7.2}, 1.0);
    scene.objects.emplace_back(casa);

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
