// ============================================================
//  iluminacao.cpp  (parte 2 de 6) - Iluminação (ambiente + pontual com Phong) e SOMBRAS
//  Compilar:  g++ -O2 -std=c++11 -fopenmp iluminacao.cpp -o iluminacao
//             (o -fopenmp é opcional: só deixa o render mais rápido)
//  Rodar:     .\iluminacao.exe     (gera saida.bmp)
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
const double EPS = 1e-4;   // "folguinha" para evitar erro numérico (ex.: sombra em si mesmo)

// ------------------------------------------------------------
// 1) Vetor 3D (pontos, direções e cores r,g,b)
// ------------------------------------------------------------
struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() {}
    Vec3(double x, double y, double z) : x(x), y(y), z(z) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s)      const { return {x * s, y * s, z * s}; }
    Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }  // cor * cor
    Vec3 operator-()              const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
};
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double length(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 normalize(const Vec3& a) { return a * (1.0 / length(a)); }
// Reflexão de um vetor I (que "chega" na superfície) em torno da normal N
Vec3 reflect(const Vec3& I, const Vec3& N) { return I - N * (2.0 * dot(I, N)); }

// ------------------------------------------------------------
// 2) Raio: ponto = origem + t * direção
// ------------------------------------------------------------
struct Ray {
    Vec3 origin, dir;
    Vec3 at(double t) const { return origin + dir * t; }
};

// ------------------------------------------------------------
// 3) Câmera (igual a esferas.cpp)
// ------------------------------------------------------------
struct Camera {
    Vec3 eye{5, 7, 15}, at{5, 0.8, 4.5}, up{0, 1, 0};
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
// 4) MATERIAL (requisito 1.3.2): como a superfície reage à luz
//    ka = cor ambiente, kd = cor difusa ("a cor" do objeto),
//    ks = cor do brilho especular, shininess = quão concentrado é o brilho
// ------------------------------------------------------------
struct Material {
    Vec3 ka, kd, ks;
    double shininess;
};

// ------------------------------------------------------------
// 5) Objetos. Todo objeto sabe responder: "esse raio me acerta?"
// ------------------------------------------------------------
struct Object;
struct Hit {
    double t = INF;           // distância ao longo do raio
    Vec3 point, normal;       // ponto atingido e normal da superfície ali
    const Object* obj = nullptr;
};

struct Object {
    std::string name;         // vai servir para o PICK (dizer qual objeto foi clicado)
    Material mat;
    virtual ~Object() {}
    virtual bool intersect(const Ray& r, Hit& h) const = 0;
};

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
        h.t = t;
        h.point = r.at(t);
        h.normal = normalize(h.point - center);
        h.obj = this;
        return true;
    }
};

// Plano: ponto + normal. Aceita limites (bmin..bmax) para ser FINITO,
// assim o chão não passa para coordenadas negativas (requisito do 1º octante).
struct Plane : Object {
    Vec3 p0, n;
    Vec3 bmin{-INF, -INF, -INF}, bmax{INF, INF, INF};
    Plane(std::string nm, Vec3 p, Vec3 normal, Vec3 lo, Vec3 hi, Material m) {
        name = nm; p0 = p; n = normalize(normal); bmin = lo; bmax = hi; mat = m;
    }

    bool intersect(const Ray& r, Hit& h) const override {
        double denom = dot(n, r.dir);
        if (std::fabs(denom) < 1e-9) return false;        // raio paralelo ao plano
        double t = dot(n, p0 - r.origin) / denom;
        if (t < EPS) return false;
        Vec3 p = r.at(t);
        if (p.x < bmin.x || p.x > bmax.x || p.y < bmin.y || p.y > bmax.y ||
            p.z < bmin.z || p.z > bmax.z) return false;  // fora do pedaço finito
        h.t = t; h.point = p; h.normal = n; h.obj = this;
        return true;
    }
};

// ------------------------------------------------------------
// 6) Luzes e Cena
// ------------------------------------------------------------
struct PointLight {                       // luz PONTUAL (requisito 1.5.1)
    Vec3 pos;
    Vec3 color;                           // intensidade (r,g,b)
    // atenuação: a luz enfraquece com a distância -> 1 / (a + b*d + c*d^2)
    double a = 1.0, b = 0.0, c = 0.01;
};

struct Scene {
    std::vector<std::unique_ptr<Object>> objects;
    std::vector<PointLight> lights;
    Vec3 ambient{0.25, 0.25, 0.30};       // luz AMBIENTE (requisito 1.5.4)
    Vec3 background{0.03, 0.03, 0.08};
};

// Acha o objeto mais próximo acertado pelo raio
bool closestHit(const Scene& s, const Ray& r, Hit& best) {
    bool found = false;
    for (const auto& o : s.objects) {
        Hit h;
        if (o->intersect(r, h) && h.t < best.t) { best = h; found = true; }
    }
    return found;
}

// SOMBRA: alguma coisa bloqueia o caminho entre o ponto e a luz?
bool inShadow(const Scene& s, const Ray& toLight, double distToLight) {
    for (const auto& o : s.objects) {
        Hit h;
        if (o->intersect(toLight, h) && h.t < distToLight) return true;
    }
    return false;
}

// ------------------------------------------------------------
// 7) ILUMINAÇÃO DE PHONG + sombra
//    cor = ka*Ambiente  +  soma_luzes[ kd*max(N·L,0) + ks*max(R·V,0)^n ] * intensidade
// ------------------------------------------------------------
Vec3 shade(const Scene& s, const Ray& ray, const Hit& hit) {
    const Material& m = hit.obj->mat;
    Vec3 N = hit.normal;
    if (dot(N, ray.dir) > 0) N = -N;                 // normal sempre virada para quem olha
    Vec3 V = -ray.dir;                                // direção até o olho

    Vec3 color = m.ka * s.ambient;                    // parte ambiente (sempre existe)

    for (const PointLight& light : s.lights) {
        Vec3 toLight = light.pos - hit.point;
        double dist = length(toLight);
        Vec3 L = toLight * (1.0 / dist);              // direção até a luz

        // raio de sombra: sai um pouquinho acima da superfície em direção à luz
        Ray shadowRay{hit.point + N * EPS, L};
        if (inShadow(s, shadowRay, dist)) continue;   // na sombra: só fica o ambiente

        double att = 1.0 / (light.a + light.b * dist + light.c * dist * dist);

        double nl = dot(N, L);
        if (nl <= 0) continue;                        // luz bate "pelas costas"
        Vec3 diffuse = m.kd * nl;

        Vec3 R = reflect(-L, N);                      // direção do reflexo da luz
        double rv = dot(R, V);
        Vec3 specular = (rv > 0) ? m.ks * std::pow(rv, m.shininess) : Vec3(0, 0, 0);

        color += (diffuse + specular) * light.color * att;
    }
    return color;
}

// ------------------------------------------------------------
// 8) Gravar BMP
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
// 9) Programa principal
// ------------------------------------------------------------
int main() {
    const int W = 500, H = 500;

    // ---- Materiais (já são 4 distintos) ----
    Material plasticoVermelho{{0.3, 0.05, 0.05}, {0.85, 0.15, 0.15}, {0.9, 0.9, 0.9}, 60};   // brilhante
    Material borrachaVerde   {{0.05, 0.25, 0.08}, {0.20, 0.70, 0.25}, {0.1, 0.1, 0.1}, 5};   // fosco
    Material metalAzul       {{0.05, 0.08, 0.30}, {0.20, 0.30, 0.90}, {0.8, 0.8, 1.0}, 120}; // quase espelhado
    Material areia           {{0.30, 0.27, 0.20}, {0.76, 0.70, 0.50}, {0.05, 0.05, 0.05}, 4}; // chão

    // ---- Cena: tudo no 1º octante (x, y, z > 0) ----
    Scene scene;
    // chão FINITO em y = 0.5, de x=0.5..9.5 e z=0.5..9.5
    scene.objects.emplace_back(new Plane("chao", {0, 0.5, 0}, {0, 1, 0},
                                         {0.5, 0.4, 0.5}, {9.5, 0.6, 9.5}, areia));
    // esferas apoiadas no chão (centro.y = 0.5 + raio)
    scene.objects.emplace_back(new Sphere("esfera_vermelha", {4.0, 2.0, 4.0}, 1.5, plasticoVermelho));
    scene.objects.emplace_back(new Sphere("esfera_verde",    {6.8, 1.5, 3.0}, 1.0, borrachaVerde));
    scene.objects.emplace_back(new Sphere("esfera_azul",     {2.0, 1.5, 5.5}, 1.0, metalAzul));

    // ---- Luz pontual (alta, à direita e à frente) ----
    PointLight sol;
    sol.pos = {9.0, 9.0, 9.0};
    sol.color = {1.0, 0.95, 0.85};
    sol.c = 0.004;
    scene.lights.push_back(sol);

    Camera cam;
    cam.updateBasis();

    std::vector<Vec3> image(W * H);

    // O #pragma abaixo divide as linhas entre os núcleos do processador
    // (só funciona se compilar com -fopenmp; sem ele, é ignorado e tudo funciona igual)
    #pragma omp parallel for schedule(dynamic)
    for (int j = 0; j < H; j++) {
        for (int i = 0; i < W; i++) {
            Ray ray = cam.rayForPixel(i, j, W, H);
            Hit hit;
            if (closestHit(scene, ray, hit))
                image[j * W + i] = shade(scene, ray, hit);
            else
                image[j * W + i] = scene.background;
        }
    }

    saveBMP("saida.bmp", image, W, H);
    std::printf("Pronto! Imagem %dx%d salva em saida.bmp\n", W, H);
    return 0;
}
