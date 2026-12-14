// ============================================================
//  esferas.cpp  (parte 1 de 6) - Primeira imagem: câmera + esferas + 500x500 pixels
//  Compilar:  g++ -O2 -std=c++11 esferas.cpp -o esferas
//  Rodar:     .\esferas.exe     (gera o arquivo saida.bmp)
// ============================================================
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <vector>
#include <algorithm>
#include <limits>

// ------------------------------------------------------------
// 1) Vetor 3D: serve para pontos, direções e cores (r,g,b)
// ------------------------------------------------------------
struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() {}
    Vec3(double x, double y, double z) : x(x), y(y), z(z) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s)      const { return {x * s, y * s, z * s}; }
};
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 normalize(const Vec3& a) {
    double len = std::sqrt(dot(a, a));
    return a * (1.0 / len);
}

// ------------------------------------------------------------
// 2) Raio: ponto = origem + t * direção   (t >= 0)
// ------------------------------------------------------------
struct Ray {
    Vec3 origin, dir;           // dir sempre normalizada
    Vec3 at(double t) const { return origin + dir * t; }
};

// ------------------------------------------------------------
// 3) Câmera (requisitos 2.1 e 2.2)
//    Eye  = posição da câmera
//    At   = ponto para onde ela olha
//    Up   = para onde é "cima"
//    d    = distância focal (distância da câmera até a janela)
//    xmin,xmax,ymin,ymax = tamanho da janela (campo de visão)
// ------------------------------------------------------------
struct Camera {
    Vec3 eye{4, 3, 12}, at{4, 3, 4}, up{0, 1, 0};
    double d = 5.0;
    double xmin = -2.5, xmax = 2.5, ymin = -2.5, ymax = 2.5;

    // Base ortonormal da câmera (u = direita, v = cima, w = trás)
    Vec3 u, v, w;
    void updateBasis() {
        w = normalize(eye - at);        // câmera olha para -w
        u = normalize(cross(up, w));
        v = cross(w, u);
    }

    // Raio que passa pelo pixel (i,j) de uma imagem W x H
    Ray rayForPixel(int i, int j, int W, int H) const {
        // posição do pixel na janela, em coordenadas de câmera
        double px = xmin + (i + 0.5) * (xmax - xmin) / W;
        double py = ymax - (j + 0.5) * (ymax - ymin) / H;   // j cresce para baixo
        // direção no mundo: px*u + py*v - d*w
        Vec3 dir = u * px + v * py - w * d;
        return {eye, normalize(dir)};
    }
};

// ------------------------------------------------------------
// 4) Esfera: resolve a equação |origem + t*dir - centro|^2 = r^2
// ------------------------------------------------------------
struct Sphere {
    Vec3 center;
    double radius;
    Vec3 color;                 // por enquanto só uma cor (materiais em transformacoes.cpp)

    // devolve true e o menor t > 0 se o raio acerta a esfera
    bool intersect(const Ray& r, double& tHit) const {
        Vec3 oc = r.origin - center;
        double b = dot(oc, r.dir);                     // (a = 1 pois dir é unitária)
        double c = dot(oc, oc) - radius * radius;
        double disc = b * b - c;
        if (disc < 0) return false;                    // errou
        double s = std::sqrt(disc);
        double t = -b - s;                             // raiz mais próxima
        if (t < 1e-4) t = -b + s;                      // câmera dentro da esfera
        if (t < 1e-4) return false;
        tHit = t;
        return true;
    }
    Vec3 normalAt(const Vec3& p) const { return normalize(p - center); }
};

// ------------------------------------------------------------
// 5) Gravar imagem BMP (formato simples, abre em qualquer sistema)
// ------------------------------------------------------------
void saveBMP(const char* name, const std::vector<Vec3>& img, int W, int H) {
    int rowSize = (3 * W + 3) & ~3;                    // linhas alinhadas em 4 bytes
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
    for (int j = H - 1; j >= 0; j--) {                 // BMP guarda de baixo para cima
        for (int i = 0; i < W; i++) {
            const Vec3& c = img[j * W + i];
            auto toByte = [](double v) {
                if (v < 0.0) v = 0.0;                  // limita a cor entre 0 e 1
                if (v > 1.0) v = 1.0;
                return (uint8_t)(v * 255.0 + 0.5);
            };
            row[3 * i + 0] = toByte(c.z);              // BMP usa ordem B,G,R
            row[3 * i + 1] = toByte(c.y);
            row[3 * i + 2] = toByte(c.x);
        }
        f.write((char*)row.data(), rowSize);
    }
}

// ------------------------------------------------------------
// 6) Programa principal: o laço do ray caster
// ------------------------------------------------------------
int main() {
    const int W = 500, H = 500;

    // Cena: três esferas (todas no 1º octante: x, y, z > 0)
    std::vector<Sphere> scene = {
        {{4.0, 3.0, 4.0}, 1.5, {0.9, 0.2, 0.2}},       // vermelha (centro)
        {{6.5, 2.0, 3.0}, 1.0, {0.2, 0.7, 0.3}},       // verde
        {{2.0, 2.0, 5.0}, 1.0, {0.2, 0.3, 0.9}},       // azul
    };

    Camera cam;
    cam.updateBasis();

    Vec3 background(0.05, 0.05, 0.12);
    std::vector<Vec3> image(W * H);

    for (int j = 0; j < H; j++) {
        for (int i = 0; i < W; i++) {
            Ray ray = cam.rayForPixel(i, j, W, H);

            // acha o objeto mais próximo acertado pelo raio
            double tBest = std::numeric_limits<double>::infinity();
            const Sphere* hit = nullptr;
            for (const Sphere& s : scene) {
                double t;
                if (s.intersect(ray, t) && t < tBest) { tBest = t; hit = &s; }
            }

            if (!hit) { image[j * W + i] = background; continue; }

            // Cor provisória: cor do objeto escurecida conforme a normal
            // se afasta da câmera (só para a esfera parecer uma esfera).
            // Em iluminacao.cpp isto vira Phong + sombra de verdade.
            Vec3 p = ray.at(tBest);
            Vec3 n = hit->normalAt(p);
            double f = std::max(0.0, dot(n, ray.dir * -1.0));
            image[j * W + i] = hit->color * (0.2 + 0.8 * f);
        }
    }

    saveBMP("saida.bmp", image, W, H);
    std::printf("Pronto! Imagem %dx%d salva em saida.bmp\n", W, H);
    return 0;
}
