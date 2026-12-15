// Geometric sampling for the centered supported PROMISE model (binary STL, mm).
// Intersect each triangle with the layer plane, join neighboring scanline
// intervals, and check whether each region overlaps the preceding layer.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>
using namespace std;
struct V {
  float x, y, z;
};
struct T {
  V a[3];
};
struct Segment {
  double lo, hi;
  int id;
};
struct Blob {
  int parent = 0;
  float lo = 1e6, hi = -1e6, lowY = 1e6, y1 = -1e6;
  bool supported = false;
  double area = 0;
};
const int NY = 3609;
struct Layer {
  vector<Segment> rows[NY];
  vector<Blob> sets;
  int root(int i) {
    while (sets[i].parent != i)
      i = sets[i].parent = sets[sets[i].parent].parent;
    return i;
  }
  void unite(int a, int b) {
    a = root(a);
    b = root(b);
    if (a == b)
      return;
    sets[b].parent = a;
    Blob &l = sets[a], &r = sets[b];
    l.lo = min(l.lo, r.lo);
    l.hi = max(l.hi, r.hi);
    l.lowY = min(l.lowY, r.lowY);
    l.y1 = max(l.y1, r.y1);
    l.supported |= r.supported;
    l.area += r.area;
  }
  void clear() {
    sets.clear();
    for (auto &r : rows)
      r.clear();
  }
};
struct P {
  double x, y;
};
double lowY = -39.731007, dy = .022;
int main(int argc, char **argv) {
  if (argc < 3 || argc > 4) {
    cerr << "Usage: layercheck model.stl height_mm [offset_fraction]\n";
    return 2;
  }
  static_assert(sizeof(T) == 36 && sizeof(int) == 4);
  ifstream in(argv[1], ios::binary | ios::ate);
  auto bytes = in.tellg();
  in.seekg(80);
  int N = 0;
  in.read((char *)&N, 4);
  if (!in || N <= 0 || bytes != 84LL + 50LL * N) {
    cerr << "Expected a little-endian binary STL\n";
    return 2;
  }
  double dz = atof(argv[2]), off = argc > 3 ? atof(argv[3]) : .5;
  if (!(dz >= .025 && dz <= .1 && off > 0 && off <= 1)) {
    cerr << "Use 0.025 to 0.1 mm and an offset in (0,1]\n";
    return 2;
  }
  vector<T> tris(N);
  vector<vector<int>> layers(6000);
  int high = 0;
  for (int i = 0; i < N; i++) {
    in.seekg(12, ios::cur);
    in.read((char *)&tris[i], 36);
    in.seekg(2, ios::cur);
    if (!in)
      return 2;
    for (const auto &p : tris[i].a) {
      if (!isfinite(p.x) || !(p.y >= lowY && p.y <= lowY + NY * dy) ||
          !(p.z >= 0 && p.z <= dz * layers.size())) {
        cerr << "Model outside the supported sampling window\n";
        return 2;
      }
    }
    auto t = tris[i].a;
    double lo = min({t[0].z, t[1].z, t[2].z}),
           hi = max({t[0].z, t[1].z, t[2].z});
    int a = max(0, int(ceil(lo / dz - off))), b = int(ceil(hi / dz - off));
    for (int j = a; j < b; j++)
      layers[j].push_back(i);
    high = max(high, b);
  }
  vector<double> row[NY];
  auto prev = make_unique<Layer>(), cur = make_unique<Layer>();
  int nbad = 0, np = 0;
  double maxarea = 0, vol = 0;
  for (int j = 0; j < high; j++) {
    double z = (j + off) * dz;
    cur->clear();
    for (int i : layers[j]) {
      auto t = tris[i].a;
      P q[3];
      int k = 0;
      for (int e = 0; e < 3; e++) {
        V a = t[e], b = t[(e + 1) % 3];
        if ((z >= a.z) == (z >= b.z))
          continue;
        if (a.z > b.z)
          swap(a, b);
        double l = (z - a.z) / (double(b.z) - a.z);
        q[k++] = {a.x + l * (double(b.x) - a.x), a.y + l * (double(b.y) - a.y)};
      }
      if (k != 2)
        continue;
      if (q[0].y > q[1].y)
        swap(q[0], q[1]);
      int a = int(ceil((q[0].y - lowY) / dy)),
          b = int(ceil((q[1].y - lowY) / dy));
      if (a < 0 || b > NY)
        return 2;
      for (int h = a; h < b; h++) {
        double ty = (lowY + h * dy - q[0].y) / (q[1].y - q[0].y);
        row[h].push_back(q[0].x + ty * (q[1].x - q[0].x));
      }
    }
    double area = 0;
    for (int h = 0; h < NY; h++) {
      auto &r = row[h];
      if (r.empty())
        continue;
      sort(r.begin(), r.end());
      if (r.size() % 2 != 0)
        np++;
      size_t u = 0, v = 0;
      for (size_t i = 1; i < r.size(); i += 2) {
        double x0 = r[i - 1], x1 = r[i];
        if (x1 - x0 < 1e-6)
          continue;
        Blob b;
        int id = cur->sets.size();
        b.parent = id;
        b.lo = x0;
        b.hi = x1;
        b.lowY = b.y1 = lowY + h * dy;
        b.area = (x1 - x0) * dy;
        area += b.area;
        auto &bot = prev->rows[h];
        while (u < bot.size() && bot[u].hi < x0 - .00001)
          u++;
        if (u < bot.size() && bot[u].lo < x1 + .00001)
          b.supported = true;
        cur->rows[h].push_back({x0, x1, id});
        cur->sets.push_back(b);
        if (h > 0) {
          auto &last = cur->rows[h - 1];
          while (v < last.size() && last[v].hi < x0 - .011)
            v++;
          for (size_t n = v; n < last.size() && last[n].lo < x1 + .011; n++)
            cur->unite(id, last[n].id);
        }
      }
      r.clear();
    }
    if (z > 1)
      maxarea = max(maxarea, area);
    vol += area * dz;
    for (int t = 0; t < (int)cur->sets.size(); t++) {
      auto b = cur->sets[t];
      if (b.parent != t || b.supported || j == 0)
        continue;
      nbad++;
      cout << j << " " << z << " " << b.area << " " << (b.lo + b.hi) / 2 << " "
           << (b.lowY + b.y1) / 2 << " " << b.hi - b.lo << " " << b.y1 - b.lowY
           << "\n";
    }
    swap(cur, prev);
  }
  cerr << "layers " << high << " unpaired rows " << np << " new islands "
       << nbad << " max layer mm2 above base " << maxarea << " vol " << vol
       << endl;
  return (np || nbad) ? 1 : 0;
}
