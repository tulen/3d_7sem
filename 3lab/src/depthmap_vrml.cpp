#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include <windows.h>
#include <windowsx.h>
#include <gl/GL.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

struct V {
    double x, y, z;
};

int W = 0, H = 0;
std::vector<double> d;
std::vector<V> v;
std::vector<unsigned> faces;

float angleX = 22, angleY = -35, zoom = 1.0f;
bool drag = false;
POINT prev{};

bool load(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;

    double hh, ww;
    f.read((char*)&hh, 8);
    f.read((char*)&ww, 8);

    if (!f || hh < 2 || ww < 2 || hh > 10000 || ww > 10000) return false;

    H = (int)hh;
    W = (int)ww;
    d.resize((size_t)H * W);
    f.read((char*)d.data(), d.size() * 8);
    if (!f) return false;

    double zmin = INFINITY, zmax = -INFINITY;
    for (double z : d) {
        if (std::isfinite(z) && z != 0) {
            zmin = std::min(zmin, z);
            zmax = std::max(zmax, z);
        }
    }
    if (!std::isfinite(zmin)) return false;

    const double zrange = zmax - zmin;
    const double zcenter = (zmin + zmax) * 0.5;

    v.resize(d.size());
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            double z = d[(size_t)y * W + x];
            if (!std::isfinite(z)) z = 0;

            v[(size_t)y * W + x] = {
                (x - W / 2.0) / (W / 2.0),
                -(y - H / 2.0) / (W / 2.0),
                z == 0 ? 0 : (z - zcenter) / (W * 0.5)
            };
        }
    }

   
    const double maxEdgeJump = std::max(1e-9, zrange * 0.06);

    auto valid = [&](unsigned i, unsigned j, unsigned k) {
        return std::isfinite(d[i])
            && std::isfinite(d[j])
            && std::isfinite(d[k])
            && d[i] != 0
            && d[j] != 0
            && d[k] != 0
            && std::abs(d[i] - d[j]) <= maxEdgeJump
            && std::abs(d[j] - d[k]) <= maxEdgeJump
            && std::abs(d[k] - d[i]) <= maxEdgeJump;
    };

    for (int y = 0; y < H - 1; y++) {
        for (int x = 0; x < W - 1; x++) {
            unsigned a = y * W + x;
            unsigned b = a + 1;
            unsigned c = a + W;
            unsigned e = c + 1;

            if (valid(a, c, b)) faces.insert(faces.end(), {a, c, b});
            if (valid(b, c, e)) faces.insert(faces.end(), {b, c, e});
        }
    }

    return true;
}

bool exportVrml(const std::string& path) {
    std::ofstream o(path);
    if (!o) return false;

    o << "#VRML V2.0 utf8\n"
      << "Shape { geometry IndexedFaceSet { solid FALSE "
      << "coord Coordinate { point [\n";

    for (auto p : v) {
        o << p.x << ' ' << p.y << ' ' << p.z << ",\n";
    }

    o << "] } coordIndex [\n";

    for (size_t i = 0; i < faces.size(); i += 3) {
        o << faces[i] << ", "
          << faces[i + 1] << ", "
          << faces[i + 2] << ", -1\n";
    }

    o << "] } }\n";
    return !!o;
}

void draw() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslatef(0, 0, -3.1f);
    glScalef(zoom, zoom, zoom);
    glRotatef(angleX, 1, 0, 0);
    glRotatef(angleY, 0, 1, 0);
    glColor3f(.2f, .72f, .95f);

    glBegin(GL_TRIANGLES);
    for (auto i : faces) {
        auto p = v[i];
        glVertex3d(p.x, p.y, p.z);
    }
    glEnd();
}

LRESULT CALLBACK wnd(HWND h, UINT m, WPARAM w, LPARAM l) {
    static HGLRC rc;

    switch (m) {
    case WM_CREATE: {
        PIXELFORMATDESCRIPTOR p = {
            sizeof(p), 1,
            PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER,
            PFD_TYPE_RGBA, 24,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            32, 0, 0, PFD_MAIN_PLANE, 0, 0, 0, 0
        };

        auto dc = GetDC(h);
        SetPixelFormat(dc, ChoosePixelFormat(dc, &p), &p);
        rc = wglCreateContext(dc);
        wglMakeCurrent(dc, rc);
        glEnable(GL_DEPTH_TEST);
        glClearColor(.07f, .08f, .11f, 1);
        return 0;
    }

    case WM_SIZE: {
        int ww = LOWORD(l), hh = HIWORD(l);
        glViewport(0, 0, ww, hh);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        double a = hh ? (double)ww / hh : 1;
        glFrustum(-a, a, -1, 1, 1, 20);
        return 0;
    }

    case WM_PAINT: {
        PAINTSTRUCT ps;
        BeginPaint(h, &ps);
        draw();
        SwapBuffers(GetDC(h));
        EndPaint(h, &ps);
        return 0;
    }

    case WM_LBUTTONDOWN:
        drag = true;
        prev = {GET_X_LPARAM(l), GET_Y_LPARAM(l)};
        SetCapture(h);
        return 0;

    case WM_LBUTTONUP:
        drag = false;
        ReleaseCapture();
        return 0;

    case WM_MOUSEMOVE:
        if (drag) {
            angleY += GET_X_LPARAM(l) - prev.x;
            angleX += GET_Y_LPARAM(l) - prev.y;
            prev = {GET_X_LPARAM(l), GET_Y_LPARAM(l)};
            InvalidateRect(h, 0, FALSE);
        }
        return 0;

    case WM_MOUSEWHEEL:
        zoom *= GET_WHEEL_DELTA_WPARAM(w) > 0 ? 1.1f : .9f;
        InvalidateRect(h, 0, FALSE);
        return 0;

    case WM_DESTROY:
        wglMakeCurrent(0, 0);
        wglDeleteContext(rc);
        PostQuitMessage(0);
        return 0;
    }

    return DefWindowProc(h, m, w, l);
}

int main(int argc, char** argv) {
    std::string input = argc > 1 ? argv[1] : "DepthMap_7.dat";
    std::string out = argc > 2 ? argv[2] : "DepthMap_7.wrl";

    if (!load(input)) {
        std::cerr << "Не удалось прочитать карту глубины: " << input
                  << "\nОжидается бинарный файл: Height, Width, затем double (64 бит).\n";
        return 1;
    }

    if (!exportVrml(out)) {
        std::cerr << "Не удалось записать VRML: " << out << "\n";
        return 2;
    }

    std::cout << "Карта " << W << "x" << H
              << ", треугольников: " << faces.size() / 3
              << "\nVRML сохранён: " << out
              << "\nЛКМ: вращение, колесо: масштаб. Закройте окно для выхода.\n";

    WNDCLASSA c{};
    c.lpfnWndProc = wnd;
    c.hInstance = GetModuleHandle(0);
    c.lpszClassName = "DepthMapViewer";
    c.hCursor = LoadCursor(0, IDC_ARROW);
    RegisterClassA(&c);

    HWND h = CreateWindowA(
        c.lpszClassName,
        "DepthMap 7 — OpenGL viewer",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        1000,
        760,
        0, 0,
        c.hInstance,
        0
    );

    if (!h) return 3;

    MSG msg;
    while (GetMessage(&msg, 0, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }

    return 0;
}