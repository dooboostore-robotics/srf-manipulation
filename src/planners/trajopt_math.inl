/* 자세 하나의 충돌 비용과 관절마다의 기울기. cpu (trajopt_backend.hpp) 와 OpenCL (trajopt_opencl.cpp) 이 이 한 벌을 같이 쓴다.
   방법은 cuRobo 의 논문 (arXiv 2310.17274 의 식 10: 거리 η 안에서 2 차로 매끈해지는 충돌 비용) 을 따랐다. 코드를 옮긴 것은 없다. 표의 뜻은 planning_scene.hpp 의 CollisionModel */
TRAJOPT_MATH(
/* n: 관절 수, at: 관절 0 – n 개를 지난 변환 (3 x 4 가 n + 1), axis · origin: 지금 자세의 관절 축과 그 위의 점 */
FN void trajopt_place(const int n, MEM real* joints, const real* q, real* at, real* axis, real* origin) {
  for (int i = 0; i < 12; ++i) at[i] = i % 5 == 0 ? 1 : 0;
  for (int j = 0; j < n; ++j) {
    real w[3]; real o[3]; real r[9]; real t[3];
    for (int k = 0; k < 3; ++k) { w[k] = joints[6 * j + k]; o[k] = joints[6 * j + 3 + k]; }
    const real c = cos(q[j]);
    const real s = sin(q[j]);
    for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) r[3 * a + b] = w[a] * w[b] * (1 - c) + (a == b ? c : 0);
    r[1] -= w[2] * s; r[2] += w[1] * s; r[3] += w[2] * s; r[5] -= w[0] * s; r[6] -= w[1] * s; r[7] += w[0] * s;
    for (int a = 0; a < 3; ++a) t[a] = o[a] - r[3 * a] * o[0] - r[3 * a + 1] * o[1] - r[3 * a + 2] * o[2];
    for (int a = 0; a < 3; ++a) {
      const real x = at[12 * j + 4 * a];
      const real y = at[12 * j + 4 * a + 1];
      const real z = at[12 * j + 4 * a + 2];
      const real d = at[12 * j + 4 * a + 3];
      for (int b = 0; b < 3; ++b) at[12 * j + 12 + 4 * a + b] = x * r[b] + y * r[3 + b] + z * r[6 + b];
      at[12 * j + 12 + 4 * a + 3] = x * t[0] + y * t[1] + z * t[2] + d;
      axis[3 * j + a] = x * w[0] + y * w[1] + z * w[2];
      origin[3 * j + a] = x * o[0] + y * o[1] + z * o[2] + d;
    }
  }
}

/* 칸 번호 c 에서의 거리 (여덟 칸 사이의 값) 와 칸마다의 기울기 g. 상자 밖이면 상자 안 가장 가까운 곳의 값에서 그만큼 뺀다 */
FN real trajopt_distance(MEM real* grid, MEM real* distances, const real* c, real* g) {
  int cell[3]; int stride[3]; real f[3]; real out[3];
  real beyond = 0;
  int n = 1;
  for (int k = 0; k < 3; ++k) {
    const int size = (int)grid[1 + k];
    const real most = size - 1;
    const real x = c[k] < 0 ? 0 : c[k] > most ? most : c[k];
    out[k] = c[k] - x;
    beyond += out[k] * out[k];
    cell[k] = (int)x;
    if (cell[k] > size - 2) cell[k] = size - 2;
    f[k] = x - cell[k];
    stride[k] = n;
    n *= size;
  }
  MEM real* v = distances + ((int)grid[0] + cell[0] + cell[1] * stride[1] + cell[2] * stride[2]);
  const real a00 = v[0] + f[0] * (v[1] - v[0]);
  const real a10 = v[stride[1]] + f[0] * (v[stride[1] + 1] - v[stride[1]]);
  const real a01 = v[stride[2]] + f[0] * (v[stride[2] + 1] - v[stride[2]]);
  const real a11 = v[stride[1] + stride[2]] + f[0] * (v[stride[1] + stride[2] + 1] - v[stride[1] + stride[2]]);
  const real b0 = a00 + f[1] * (a10 - a00);
  const real b1 = a01 + f[1] * (a11 - a01);
  g[0] = (1 - f[2]) * ((1 - f[1]) * (v[1] - v[0]) + f[1] * (v[stride[1] + 1] - v[stride[1]])) + f[2] * ((1 - f[1]) * (v[stride[2] + 1] - v[stride[2]]) + f[1] * (v[stride[1] + stride[2] + 1] - v[stride[1] + stride[2]]));
  g[1] = (1 - f[2]) * (a10 - a00) + f[2] * (a11 - a01);
  g[2] = b1 - b0;
  real d = b0 + f[2] * (b1 - b0);
  if (beyond > 0) {
    const real away = sqrt(beyond);
    d -= away * grid[4];
    for (int k = 0; k < 3; ++k) if (out[k] != 0) g[k] = -out[k] / away * grid[4];
  }
  return d;
}

/* 공 하나와 거리장 하나. 비용을 돌려주고 관절마다의 기울기를 slope 에 더한다 */
FN real trajopt_pair(MEM real* pair, MEM real* spheres, MEM real* grids, MEM real* distances, const real* at, const real* axis, const real* origin, real* slope) {
  MEM real* ball = spheres + 5 * (int)pair[0];
  MEM real* grid = grids + 19 * (int)pair[1];
  const int depth = (int)ball[4];
  const int base = (int)grid[5];
  const real* m = at + 12 * depth;
  const real* b = at + 12 * base;
  real p[3]; real inner[3]; real c[3]; real g[3]; real h[3];
  for (int k = 0; k < 3; ++k) p[k] = m[4 * k] * ball[0] + m[4 * k + 1] * ball[1] + m[4 * k + 2] * ball[2] + m[4 * k + 3];
  for (int k = 0; k < 3; ++k) inner[k] = b[k] * (p[0] - b[3]) + b[4 + k] * (p[1] - b[7]) + b[8 + k] * (p[2] - b[11]);
  int outside = 0;
  for (int k = 0; k < 3; ++k) {
    c[k] = grid[6 + 4 * k] * inner[0] + grid[7 + 4 * k] * inner[1] + grid[8 + 4 * k] * inner[2] + grid[9 + 4 * k];
    if (!(c[k] >= 0) || !(c[k] <= grid[1 + k] - 1)) outside = 1;
  }
  if (outside && !(grid[18] > 0)) return 0;
  const real eta = pair[3];
  const real deep = pair[2] + eta + ball[3] - trajopt_distance(grid, distances, c, g);
  if (!(deep > 0)) return 0;
  const real push = deep < eta ? deep / eta : 1;
  for (int k = 0; k < 3; ++k) h[k] = grid[6 + k] * g[0] + grid[10 + k] * g[1] + grid[14 + k] * g[2];
  for (int k = 0; k < 3; ++k) g[k] = b[4 * k] * h[0] + b[4 * k + 1] * h[1] + b[4 * k + 2] * h[2];
  for (int j = base; j < depth; ++j) {
    real x[3];
    for (int k = 0; k < 3; ++k) x[k] = p[k] - origin[3 * j + k];
    slope[j] -= push * (axis[3 * j] * (x[1] * g[2] - x[2] * g[1]) + axis[3 * j + 1] * (x[2] * g[0] - x[0] * g[2]) + axis[3 * j + 2] * (x[0] * g[1] - x[1] * g[0]));
  }
  return deep < eta ? deep * deep / (2 * eta) : deep - eta / 2;
}
)
