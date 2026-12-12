#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
struct V {
	double x{}, y{}, z{};
};
V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator*(V a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
V norm(V a) {
	double l = std::sqrt(dot(a, a));
	return l > 1e-12 ? a * (1 / l) : V{0, 0, 1};
}
// Параметры запуска программы.
struct Config {
	std::string input = "data/DepthMap_7.dat", output = "output", format = "obj",
				model = "oren_nayar";
	double scale = 0.035, lightX = -0.35, lightY = -0.45, lightZ = 0.82, cameraX = 0,
		   cameraY = -1.8, cameraZ = 1.35, ambient = .18, diffuse = .8, specular = .25,
		   shininess = 48, roughness = .55;
	int width = 960, height = 720;
};
std::string readText(const fs::path &p) {
	std::ifstream f(p);
	if (!f)
		throw std::runtime_error("Cannot open config: " + p.string());
	std::ostringstream s;
	s << f.rdbuf();
	return s.str();
}
std::string value(const std::string &s, const std::string &key, const std::string &fallback) {
	auto p = s.find("\"" + key + "\"");
	if (p == s.npos)
		return fallback;
	p = s.find(':', p);
	if (p == s.npos)
		return fallback;
	p = s.find_first_not_of(" \t\r\n\"", p + 1);
	if (p == s.npos)
		return fallback;
	auto e = s.find_first_of("\",}\r\n", p);
	return s.substr(p, e - p);
}
double number(const std::string &s, const std::string &k, double d) {
	try {
		return std::stod(value(s, k, ""));
	} catch (...) {
		return d;
	}
}
Config config(const fs::path &p) {
	Config c;
	if (!fs::exists(p))
		return c;
	auto s = readText(p);
	c.input = value(s, "file_name", c.input);
	c.output = value(s, "output_dir", c.output);
	c.format = value(s, "format", c.format);
	c.model = value(s, "model", c.model);
	c.scale = number(s, "scale", c.scale);
	c.lightX = number(s, "Lx", c.lightX);
	c.lightY = number(s, "Ly", c.lightY);
	c.lightZ = number(s, "Lz", c.lightZ);
	c.cameraX = number(s, "x", c.cameraX);
	c.cameraY = number(s, "y", c.cameraY);
	c.cameraZ = number(s, "z", c.cameraZ);
	c.width = (int)number(s, "width", c.width);
	c.height = (int)number(s, "height", c.height);
	c.ambient = number(s, "ambient", c.ambient);
	c.diffuse = number(s, "diffuse", c.diffuse);
	c.specular = number(s, "specular", c.specular);
	c.shininess = number(s, "shininess", c.shininess);
	c.roughness = number(s, "roughness", c.roughness);
	if (c.model != "lambert" && c.model != "phong" && c.model != "oren_nayar")
		throw std::runtime_error("model must be lambert, phong, or oren_nayar");
	if (c.format != "obj" && c.format != "ply" && c.format != "stl")
		throw std::runtime_error("format must be obj, ply, or stl");
	if (c.width < 64 || c.height < 64 || c.width > 4096 || c.height > 4096)
		throw std::runtime_error("image dimensions must be between 64 and 4096");
	return c;
}
struct Mesh {
	int w, h;
	std::vector<double> z;
	std::vector<V> p, n;
	std::vector<std::array<int, 3>> t;
};
// Чтение карты глубины и построение сетки.
Mesh load(const fs::path &path, double scale) {
	std::ifstream f(path, std::ios::binary);
	if (!f)
		throw std::runtime_error("Cannot open depth map: " + path.string());
	double hd, wd;
	f.read((char *)&hd, 8);
	f.read((char *)&wd, 8);
	int h = (int)hd, w = (int)wd;
	if (w < 2 || h < 2 || w > 10000 || h > 10000)
		throw std::runtime_error("Invalid depth-map dimensions");
	Mesh m{};
	m.w = w;
	m.h = h;
	m.z.resize((size_t)w * h);
	f.read((char *)m.z.data(), (std::streamsize)m.z.size() * 8);
	if ((size_t)f.gcount() != m.z.size() * 8)
		throw std::runtime_error("Truncated depth map");
	m.p.resize(m.z.size());
	m.n.resize(m.z.size());
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			auto i = (size_t)y * w + x;
			m.p[i] = {(x - w / 2) * scale, (h / 2 - y) * scale, m.z[i] * scale};
		}
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			int xm = std::max(0, x - 1), xp = std::min(w - 1, x + 1), ym = std::max(0, y - 1),
				yp = std::min(h - 1, y + 1);
			V dx = m.p[(size_t)y * w + xp] - m.p[(size_t)y * w + xm],
			  dy = m.p[(size_t)yp * w + x] - m.p[(size_t)ym * w + x];
			m.n[(size_t)y * w + x] = norm(cross(dx, dy));
		}
	for (int y = 0; y < h - 1; y++)
		for (int x = 0; x < w - 1; x++) {
			int a = y * w + x, b = a + 1, c = a + w, d = c + 1;
			if (m.z[a] != 0 && m.z[b] != 0 && m.z[c] != 0 && m.z[d] != 0) {
				m.t.push_back({a, c, b});
				m.t.push_back({b, c, d});
			}
		}
	return m;
}
// Расчёт цвета по выбранной модели отражения.
V shade(const Config &c, V n, V p) {
	V l = norm({c.lightX, c.lightY, c.lightZ}),
	  v = norm({c.cameraX - p.x, c.cameraY - p.y, c.cameraZ - p.z});
	double nl = std::max(0.0, dot(n, l)), nv = std::max(0.0, dot(n, v)), diff = nl, spec = 0;
	if (c.model == "phong") {
		V r = norm(n * (2 * nl) - l);
		spec = std::pow(std::max(0.0, dot(r, v)), c.shininess);
	} else if (c.model == "oren_nayar") {
		double s2 = c.roughness * c.roughness, A = 1 - .5 * s2 / (s2 + .33),
			   B = .45 * s2 / (s2 + .09);
		double si = std::sqrt(std::max(0.0, 1 - nl * nl)),
			   sv = std::sqrt(std::max(0.0, 1 - nv * nv));
		double alpha = std::max(std::acos(std::clamp(nl, 0.0, 1.0)),
								std::acos(std::clamp(nv, 0.0, 1.0))),
			   beta = std::min(std::acos(std::clamp(nl, 0.0, 1.0)),
							   std::acos(std::clamp(nv, 0.0, 1.0)));
		double az = si * sv > 1e-8 ? std::max(0.0, (dot(l, v) - nl * nv) / (si * sv)) : 0;
		diff = nl * (A + B * az * std::sin(alpha) * std::tan(beta));
	}
	V h = norm(l + v);
	if (c.model != "lambert")
		spec = std::max(spec, std::pow(std::max(0.0, dot(n, h)), c.shininess) * .45);
	double k = std::clamp(.38 + c.ambient * .25 + c.diffuse * diff + c.specular * spec, 0.0, 1.0);
	return {k * (.42 + .5 * std::max(0.0, n.z)), k * (.52 + .42 * std::max(0.0, n.z)),
			k * (.62 + .34 * std::max(0.0, n.z))};
}
struct Image {
	int w, h;
	std::vector<uint8_t> rgb;
};
// Перспективная проекция и растеризация поверхности.
Image render(const Mesh &m, const Config &c) {
	Image im{c.width, c.height, std::vector<uint8_t>((size_t)c.width * c.height * 3, 24)};
	std::vector<double> zbuf((size_t)c.width * c.height, -1e30);

	// The camera vector in JSON is an offset direction from the mesh center.
	// Its distance is fitted to the mesh bounds so the full object stays visible.
	V lo = m.p.front(), hi = m.p.front();
	for (const auto &p : m.p) {
		lo.x = std::min(lo.x, p.x);
		lo.y = std::min(lo.y, p.y);
		lo.z = std::min(lo.z, p.z);
		hi.x = std::max(hi.x, p.x);
		hi.y = std::max(hi.y, p.y);
		hi.z = std::max(hi.z, p.z);
	}
	V target = (lo + hi) * .5;
	V cameraDirection = norm({c.cameraX, c.cameraY, c.cameraZ});
	V forward = cameraDirection * (-1), worldUp{0, 0, 1};
	if (std::abs(dot(forward, worldUp)) > .98)
		worldUp = {0, 1, 0};
	V right = norm(cross(forward, worldUp)), up = norm(cross(right, forward));
	double focal = .5 * c.height / std::tan(22.0 * 3.14159265358979323846 / 180.0);
	double distance = 1.0;
	for (const auto &p : m.p) {
		V rel = p - target;
		double viewDepth = dot(rel, forward);
		double needX = std::abs(dot(rel, right)) * focal / (c.width * .45) - viewDepth;
		double needY = std::abs(dot(rel, up)) * focal / (c.height * .45) - viewDepth;
		distance = std::max(distance, std::max(needX, needY));
	}
	V eye = target + cameraDirection * distance;
	Config lightingConfig = c;
	lightingConfig.cameraX = eye.x;
	lightingConfig.cameraY = eye.y;
	lightingConfig.cameraZ = eye.z;
	std::vector<std::array<double, 3>> q(m.p.size());
	for (size_t i = 0; i < m.p.size(); ++i) {
		V rel = m.p[i] - eye;
		double depth = dot(rel, forward);
		if (depth <= 1e-6) {
			q[i] = {-1e9, -1e9, -1e30};
			continue;
		}
		q[i] = {c.width * .5 + dot(rel, right) * focal / depth,
				c.height * .5 - dot(rel, up) * focal / depth, -depth};
	}
	auto edge = [](double ax, double ay, double bx, double by, double x, double y) {
		return (x - ax) * (by - ay) - (y - ay) * (bx - ax);
	};
	for (auto tri : m.t) {
		auto a = q[tri[0]], b = q[tri[1]], d = q[tri[2]];
		if (a[2] < -1e29 || b[2] < -1e29 || d[2] < -1e29)
			continue;
		double area = edge(a[0], a[1], b[0], b[1], d[0], d[1]);
		if (std::abs(area) < 1e-9)
			continue;
		int x0 = std::max(0, (int)std::floor(std::min({a[0], b[0], d[0]}))),
			x1 = std::min(c.width - 1, (int)std::ceil(std::max({a[0], b[0], d[0]}))),
			y0 = std::max(0, (int)std::floor(std::min({a[1], b[1], d[1]}))),
			y1 = std::min(c.height - 1, (int)std::ceil(std::max({a[1], b[1], d[1]})));
		V nn = norm(m.n[tri[0]] + m.n[tri[1]] + m.n[tri[2]]),
		  pp = (m.p[tri[0]] + m.p[tri[1]] + m.p[tri[2]]) * (1.0 / 3);
		V col = shade(lightingConfig, nn, pp);
		for (int y = y0; y <= y1; y++)
			for (int x = x0; x <= x1; x++) {
				double u = edge(b[0], b[1], d[0], d[1], x + .5, y + .5) / area,
					   v = edge(d[0], d[1], a[0], a[1], x + .5, y + .5) / area, w = 1 - u - v;
				if (u < 0 || v < 0 || w < 0)
					continue;
				double zz = u * a[2] + v * b[2] + w * d[2];
				auto i = (size_t)y * c.width + x;
				if (zz <= zbuf[i])
					continue;
				zbuf[i] = zz;
				im.rgb[i * 3] = (uint8_t)(col.x * 255);
				im.rgb[i * 3 + 1] = (uint8_t)(col.y * 255);
				im.rgb[i * 3 + 2] = (uint8_t)(col.z * 255);
			}
	}
	return im;
}
void bmp(const Image &i, const fs::path &p) {
	std::ofstream f(p, std::ios::binary);
	int row = (i.w * 3 + 3) & ~3, size = 54 + row * i.h;
	f.put('B');
	f.put('M');
	uint32_t v = size;
	f.write((char *)&v, 4);
	uint32_t z = 0, off = 54;
	f.write((char *)&z, 4);
	f.write((char *)&off, 4);
	uint32_t h = 40;
	f.write((char *)&h, 4);
	int32_t w = i.w, hh = i.h;
	f.write((char *)&w, 4);
	f.write((char *)&hh, 4);
	uint16_t planes = 1, bits = 24;
	f.write((char *)&planes, 2);
	f.write((char *)&bits, 2);
	uint32_t zero = 0;
	f.write((char *)&zero, 4);
	v = row * i.h;
	f.write((char *)&v, 4);
	int32_t ppm = 2835;
	f.write((char *)&ppm, 4);
	f.write((char *)&ppm, 4);
	f.write((char *)&zero, 4);
	f.write((char *)&zero, 4);
	std::vector<char> line(row);
	for (int y = i.h - 1; y >= 0; y--) {
		for (int x = 0; x < i.w; x++) {
			auto k = ((size_t)y * i.w + x) * 3;
			line[x * 3] = i.rgb[k + 2];
			line[x * 3 + 1] = i.rgb[k + 1];
			line[x * 3 + 2] = i.rgb[k];
		}
		f.write(line.data(), row);
	}
}
// Экспорт оболочки в выбранный формат.
void exportMesh(const Mesh &m, const fs::path &p, const std::string &fmt) {
	std::ofstream f(p);
	f << std::setprecision(7);
	if (fmt == "obj") {
		for (auto v : m.p)
			f << "v " << v.x << ' ' << v.y << ' ' << v.z << '\n';
		for (auto n : m.n)
			f << "vn " << n.x << ' ' << n.y << ' ' << n.z << '\n';
		for (auto t : m.t)
			f << "f " << t[0] + 1 << "//" << t[0] + 1 << ' ' << t[1] + 1 << "//" << t[1] + 1 << ' '
			  << t[2] + 1 << "//" << t[2] + 1 << '\n';
	} else if (fmt == "ply") {
		f << "ply\nformat ascii 1.0\nelement vertex " << m.p.size()
		  << "\nproperty float x\nproperty float y\nproperty float z\nelement face " << m.t.size()
		  << "\nproperty list uchar int vertex_indices\nend_header\n";
		for (auto v : m.p)
			f << v.x << ' ' << v.y << ' ' << v.z << '\n';
		for (auto t : m.t)
			f << "3 " << t[0] << ' ' << t[1] << ' ' << t[2] << '\n';
	} else if (fmt == "stl") {
		f << "solid depthmap\n";
		for (auto t : m.t) {
			V n = norm(cross(m.p[t[1]] - m.p[t[0]], m.p[t[2]] - m.p[t[0]]));
			f << " facet normal " << n.x << ' ' << n.y << ' ' << n.z << "\n  outer loop\n";
			for (int a : t)
				f << "   vertex " << m.p[a].x << ' ' << m.p[a].y << ' ' << m.p[a].z << '\n';
			f << "  endloop\n endfacet\n";
		}
		f << "endsolid depthmap\n";
	} else
		throw std::runtime_error("format must be obj, ply, or stl");
}
void canvas(const Image &i, const fs::path &p) {
	std::ofstream f(p);
	f << "<!doctype html><html><meta charset=utf-8><title>Depth map "
		 "viewer</title><style>body{background:#171923;color:#eee;font:16px "
		 "sans-serif;text-align:center}canvas{max-width:95vw;max-height:88vh;image-rendering:auto}<"
		 "/style><body><h2>DepthMap_7 — "
	  << i.w << " × " << i.h << "</h2><canvas id=\"c\" width=\"" << i.w << "\" height=\"" << i.h
	  << "\"></canvas><script>const d='";
	static const char *b = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	std::vector<unsigned char> bytes;
	bytes.reserve((size_t)i.w * i.h * 4);
	for (int y = 0; y < i.h; y++)
		for (int x = 0; x < i.w; x++) {
			auto k = ((size_t)y * i.w + x) * 3;
			bytes.push_back(i.rgb[k]);
			bytes.push_back(i.rgb[k + 1]);
			bytes.push_back(i.rgb[k + 2]);
			bytes.push_back(255);
		}
	for (size_t j = 0; j < bytes.size(); j += 3) {
		unsigned a = bytes[j], bb = j + 1 < bytes.size() ? bytes[j + 1] : 0,
				 cc = j + 2 < bytes.size() ? bytes[j + 2] : 0;
		f << b[a >> 2] << b[((a & 3) << 4) | (bb >> 4)]
		  << (j + 1 < bytes.size() ? b[((bb & 15) << 2) | (cc >> 6)] : '=')
		  << (j + 2 < bytes.size() ? b[cc & 63] : '=');
	}
	f << "';let raw=atob(d),pix=new Uint8ClampedArray(raw.length);for(let "
		 "i=0;i<raw.length;i++)pix[i]=raw.charCodeAt(i);let "
		 "ctx=document.getElementById('c').getContext('2d');ctx.putImageData(new ImageData(pix,"
	  << i.w << ',' << i.h << "),0,0);</script></body></html>";
}
int main(int argc, char **argv) {
	try {
		fs::path cfg = argc > 1 ? argv[1] : "config.json";
		Config c = config(cfg);
		fs::path root = cfg.has_parent_path() ? cfg.parent_path() : fs::current_path();
		fs::path input = c.input;
		if (input.is_relative())
			input = root / input;
		fs::path out = c.output;
		if (out.is_relative())
			out = root / out;
		fs::create_directories(out);
		auto m = load(input, c.scale);
		auto im = render(m, c);
		bmp(im, out / "preview.bmp");
		canvas(im, out / "canvas.html");
		exportMesh(m, out / ("surface." + c.format), c.format);
		std::cout << "Loaded " << m.w << 'x' << m.h << ", triangles: " << m.t.size()
				  << "\nRendered: " << (out / "preview.bmp")
				  << "\nCanvas: " << (out / "canvas.html")
				  << "\nExport: " << (out / ("surface." + c.format)) << "\n";
		return 0;
	} catch (const std::exception &e) {
		std::cerr << "Error: " << e.what() << '\n';
		return 1;
	}
}
