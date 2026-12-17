// Orthographic hidden-surface pass. Each row is a triangle of screen xyz
// positions followed by its three display channels. The caller fits the view.
#include <algorithm>
#include <cmath>
#include <cstdint>
extern "C" void paint(int n, const float *data, int w, int h, float *depth,
                      uint8_t *color) {
  using namespace std;
  for (int i = 0; i < n; ++i, data += 12) {
    float x = data[0], y = data[1], z = data[2], x1 = data[3], y1 = data[4],
          x2 = data[6], y2 = data[7];
    float a = x1 - x, b = x2 - x, c = y1 - y, d = y2 - y, det = a * d - b * c;
    if (abs(det) < 1e-7)
      continue;
    const int x0 = max(0, (int)ceil(min({x, x1, x2}))),
              xn = min(w - 1, (int)floor(max({x, x1, x2})));
    const int y0 = max(0, (int)ceil(min({y, y1, y2}))),
              yn = min(h - 1, (int)floor(max({y, y1, y2})));
    for (int j = y0; j <= yn; ++j)
      for (int k = x0; k <= xn; ++k) {
        float s = (d * (k - x) - b * (j - y)) / det,
              t = (a * (j - y) - c * (k - x)) / det;
        if (s < -.00001 || t < -.00001 || s + t > 1.00001)
          continue;
        int p = j * w + k;
        float v = z + s * (data[5] - z) + t * (data[8] - z);
        if (v <= depth[p])
          continue;
        depth[p] = v;
        for (int u = 0; u < 3; ++u)
          color[p * 3 + u] = (uint8_t)data[9 + u];
      }
  }
}
