// The planner's inner loops (see mowbite_planner/native.py): the same steps on doubles as the Python they stand in for,
// so the same plans, to the bit. Built without contracting to fused multiply-adds (-ffp-contract=off): those round
// once where Python rounds twice.
#if defined(__has_include)
#if __has_include(<Python.h>)
#define MB_PYTHON  // (lists of poses made here too, see the end)
#include <Python.h>
#endif
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <map>
#include <vector>

extern "C" int32_t mb_version() { return 7; }

// --- nooks.py: the search's tree ------------------------------------------------------------------------------------

namespace {

struct Item {
  double x, y, cost;
  int32_t par;
  int16_t h;
  int8_t by;
};

struct Steps {
  int32_t ways, total;             // steps, parts of all of them
  std::vector<double> dx, dy, cost;  // [heading * total + part], [step]
  std::vector<int32_t> to, first, last;
};

struct Tree {
  int64_t n, m, kn, km;  // cells, keys
  int32_t headings, key;
  double bucket;
  const Steps* steps;
  uint8_t* seen;  // (Python's)
  // for each place and heading the cheapest bucket something waits in for it, with the tree's number (Python's, one for
  // all trees of a window, so it's never cleared): what waits there later comes too late
  uint32_t *queued, number;
  static const uint32_t MOST = 4095;  // buckets told apart
  std::map<int64_t, std::vector<Item>> todo;
  int64_t next = 0, last = 0;
  std::vector<double> x, y, cost;
  std::vector<int16_t> h;
  std::vector<int32_t> par;
  std::vector<int8_t> by;

  int64_t key_of(double px, double py, int64_t head) const {
    return (head * kn + int64_t(px + 0.5) / key) * km + int64_t(py + 0.5) / key;
  }
};

}  // namespace

extern "C" {

void* mb_steps_new(int32_t headings, int32_t ways, int32_t total, const double* dx, const double* dy,
                   const int32_t* to, const double* cost, const int32_t* first, const int32_t* last) {
  Steps* s = new Steps;
  s->ways = ways;
  s->total = total;
  const size_t all = size_t(headings) * total;
  s->dx.assign(dx, dx + all);
  s->dy.assign(dy, dy + all);
  s->to.assign(to, to + all);
  s->cost.assign(cost, cost + ways);
  s->first.assign(first, first + ways);
  s->last.assign(last, last + ways);
  return s;
}

void mb_steps_free(void* s) { delete static_cast<Steps*>(s); }

void* mb_tree_new(const void* steps, int64_t n, int64_t m, int64_t kn, int64_t km, int32_t headings, int32_t key,
                  double bucket, uint8_t* seen, uint32_t* queued, uint32_t number, int64_t count, const double* x,
                  const double* y, const int64_t* h) {
  Tree* t = new Tree;
  t->n = n;
  t->m = m;
  t->kn = kn;
  t->km = km;
  t->headings = headings;
  t->key = key;
  t->bucket = bucket;
  t->steps = static_cast<const Steps*>(steps);
  t->seen = seen;
  t->queued = queued;
  t->number = number << 12;
  std::vector<Item>& v = t->todo[0];
  v.reserve(count);
  for (int64_t i = 0; i < count; ++i) v.push_back({x[i], y[i], 0.0, -1, int16_t(h[i]), -1});
  return t;
}

void mb_tree_free(void* t) { delete static_cast<Tree*>(t); }

// Up to cost (m), or till about `most` states more are in (then to be called again): state[0..2] the next bucket, the
// last there is any in, how many states there are.
void mb_tree_grow(void* tree, const uint8_t* ok, const uint8_t* turns, double cost, int64_t most, int64_t* state) {
  Tree& t = *static_cast<Tree*>(tree);
  const Steps& s = *t.steps;
  const int64_t cells = int64_t(t.headings) * t.n * t.m;
  const size_t before = t.x.size();
  while (double(t.next) <= std::min(double(t.last), cost / t.bucket) && int64_t(t.x.size() - before) < most) {
    const int64_t b = t.next++;
    auto it = t.todo.find(b);
    if (it == t.todo.end()) continue;
    const std::vector<Item> now = std::move(it->second);
    t.todo.erase(it);
    const size_t at = t.x.size();
    for (const Item& i : now) {
      uint8_t& seen = t.seen[t.key_of(i.x, i.y, i.h)];
      if (seen) continue;
      seen = 1;
      t.x.push_back(i.x);
      t.y.push_back(i.y);
      t.h.push_back(i.h);
      t.par.push_back(i.par);
      t.by.push_back(i.by);
      t.cost.push_back(i.cost);
    }
    for (size_t i = at; i < t.x.size(); ++i) {
      const double x = t.x[i], y = t.y[i], c = t.cost[i];
      const double *dx = &s.dx[size_t(t.h[i]) * s.total], *dy = &s.dy[size_t(t.h[i]) * s.total];
      const int32_t* to = &s.to[size_t(t.h[i]) * s.total];
      for (int32_t q = 0; q < s.ways; ++q) {
        const uint8_t* good = q ? turns : ok;  // (the first step goes straight on)
        bool all = true;
        for (int32_t k = s.first[q]; k <= s.last[q] && all; ++k) {
          const int64_t cell = (to[k] * t.n + int64_t(x + dx[k] + 0.5)) * t.m + int64_t(y + dy[k] + 0.5);
          all = cell >= 0 && cell < cells && good[cell];
        }
        if (!all) continue;
        const int32_t j = s.last[q];
        const double x2 = x + dx[j], y2 = y + dy[j], c2 = c + s.cost[q];
        const int64_t key = t.key_of(x2, y2, to[j]);
        if (t.seen[key]) continue;
        const int64_t into = std::max(int64_t(std::nearbyint(c2 / t.bucket)), b + 1);
        t.last = std::max(t.last, into);
        const uint32_t was = t.queued[key], now_in = uint32_t(std::min<int64_t>(into, Tree::MOST));
        if ((was & ~Tree::MOST) == t.number && (was & Tree::MOST) <= now_in && now_in < Tree::MOST) continue;
        t.queued[key] = t.number | now_in;
        t.todo[into].push_back({x2, y2, c2, int32_t(i), int16_t(to[j]), int8_t(q)});
      }
    }
  }
  state[0] = t.next;
  state[1] = t.last;
  state[2] = int64_t(t.x.size());
}

// Where the states are kept (till the tree grows on): x, y, heading, the state before, the step from there, the cost.
void mb_tree_states(void* tree, const void** out) {
  Tree& t = *static_cast<Tree*>(tree);
  out[0] = t.x.data();
  out[1] = t.y.data();
  out[2] = t.h.data();
  out[3] = t.par.data();
  out[4] = t.by.data();
  out[5] = t.cost.data();
}

// The states got to that are goals (nooks.Search.nearest): which and what they're worth, how many.
int64_t mb_tree_goals(void* tree, const uint8_t* stuck, const double* gain, const uint8_t* mine, const double* blade,
                      double least, const uint8_t* off, int64_t offs, int64_t* which, double* worth) {
  const Tree& t = *static_cast<Tree*>(tree);
  int64_t found = 0;
  for (size_t i = 0; i < t.x.size(); ++i) {
    if (t.par[i] < 0 || (int64_t(i) < offs && off[i])) continue;
    const int64_t a = int64_t(t.x[i] + blade[2 * t.h[i]] + 0.5), b = int64_t(t.y[i] + blade[2 * t.h[i] + 1] + 0.5);
    const int64_t cell = a * t.m + b;
    if (!mine[cell] || !(gain[cell] >= least) || !(gain[cell] > 0.0)) continue;
    if (stuck[t.key_of(t.x[i], t.y[i], t.h[i])]) continue;
    which[found] = int64_t(i);
    worth[found++] = gain[cell];
  }
  return found;
}

// The first state from `from` on in one of cells, -1: none.
int64_t mb_tree_first_in(void* tree, const uint8_t* cells, int64_t from) {
  const Tree& t = *static_cast<Tree*>(tree);
  for (size_t i = size_t(from); i < t.x.size(); ++i)
    if (cells[int64_t(t.x[i] + 0.5) * t.m + int64_t(t.y[i] + 0.5)]) return int64_t(i);
  return -1;
}

// --- nooks.py: where the body fits ----------------------------------------------------------------------------------

// For each cell of space (n x m) whether every cell (i, j) of mask (2 reach + 1 a side, its middle on the cell) lies in
// space, those reaching past the edge not, and in which it's asked at all (may). 64 cells at once.
void mb_fits(const uint8_t* space, const uint8_t* may, int64_t n, int64_t m, const uint8_t* masks, int32_t count,
             int32_t reach, uint8_t* out) {
  const int32_t side = 2 * reach + 1;
  const int64_t words = (m + 63) / 64 + 1;
  int32_t levels = 1;
  while ((1 << levels) <= side) ++levels;
  // runs[k]: bit j of a row: whether any of the 2^k cells from j on isn't in space
  std::vector<std::vector<uint64_t>> runs(levels, std::vector<uint64_t>(size_t(n * words), ~uint64_t(0)));
  for (int64_t i = 0; i < n; ++i)
    for (int64_t j = 0; j < m; ++j)
      if (space[i * m + j]) runs[0][size_t(i * words + j / 64)] &= ~(uint64_t(1) << (j % 64));
  auto shifted = [&](const uint64_t* row, int64_t by, int64_t w) -> uint64_t {  // word w of row's cells `by` further on
    const int64_t bit = w * 64 + by, a = bit >> 6;
    const int r = int(bit & 63);
    const uint64_t lo = a >= 0 && a < words ? row[a] : ~uint64_t(0);
    if (!r) return lo;
    const uint64_t hi = a + 1 >= 0 && a + 1 < words ? row[a + 1] : ~uint64_t(0);
    return (lo >> r) | (hi << (64 - r));
  };
  for (int32_t k = 1; k < levels; ++k)
    for (int64_t i = 0; i < n; ++i) {
      const uint64_t* from = &runs[k - 1][size_t(i * words)];
      uint64_t* into = &runs[k][size_t(i * words)];
      for (int64_t w = 0; w < words; ++w) into[w] = from[w] | shifted(from, int64_t(1) << (k - 1), w);
    }
  std::vector<uint64_t> bad(static_cast<size_t>(words));
  std::vector<uint8_t> any(static_cast<size_t>(n));
  for (int64_t i = 0; i < n; ++i) any[size_t(i)] = std::memchr(may + i * m, 1, size_t(m)) != nullptr;
  for (int32_t h = 0; h < count; ++h) {
    const uint8_t* mask = masks + size_t(h) * side * side;
    struct Run { int32_t row, a, b, k; };
    std::vector<Run> all;
    for (int32_t i = 0; i < side; ++i)
      for (int32_t j = 0; j < side; ++j) {
        if (!mask[i * side + j]) continue;
        int32_t e = j;
        while (e + 1 < side && mask[i * side + e + 1]) ++e;
        int32_t k = 0;
        while ((2 << k) <= e - j + 1) ++k;
        all.push_back({i - reach, j - reach, e - reach + 1 - (1 << k), k});
        j = e;
      }
    for (int64_t i = 0; i < n; ++i) {
      uint8_t* o = out + (h * n + i) * m;
      if (!any[size_t(i)]) {
        std::memset(o, 0, size_t(m));
        continue;
      }
      std::fill(bad.begin(), bad.end(), 0);
      for (const Run& r : all) {
        if (i + r.row < 0 || i + r.row >= n) {
          std::fill(bad.begin(), bad.end(), ~uint64_t(0));
          break;
        }
        const uint64_t* row = &runs[r.k][size_t((i + r.row) * words)];
        for (int64_t w = 0; w < words; ++w) bad[size_t(w)] |= shifted(row, r.a, w) | shifted(row, r.b, w);
      }
      for (int64_t j = 0; j < m; ++j) o[j] = may[i * m + j] & uint8_t(~(bad[size_t(j / 64)] >> (j % 64)) & 1);
    }
  }
}

// Which points (x0 + i step, y0 + j step), as numpy works them out, lie in the polygon whose rings' edges are given
// (x1, y1, x2, y2 each): 1 in, 0 not, 2: too close to an edge to say here.
void mb_grid_in(const double* edges, int64_t count, const double* xs, int64_t n, const double* ys, int64_t m,
                uint8_t* out) {
  const double near = 1e-7;
  std::vector<int32_t> flips(static_cast<size_t>(m + 1));
  std::vector<std::vector<int64_t>> by(static_cast<size_t>(n));  // (the edges of each column)
  for (int64_t e = 0; e < count; ++e) {
    const double lo = std::min(edges[4 * e], edges[4 * e + 2]) - near, hi = std::max(edges[4 * e], edges[4 * e + 2]) + near;
    for (int64_t i = std::lower_bound(xs, xs + n, lo) - xs; i < n && xs[i] <= hi; ++i) by[size_t(i)].push_back(e);
  }
  for (int64_t i = 0; i < n; ++i) {
    const double x = xs[i];
    uint8_t* o = out + i * m;
    std::fill(flips.begin(), flips.end(), 0);
    std::memset(o, 0, size_t(m));
    for (int64_t e : by[size_t(i)]) {
      const double *p = edges + 4 * e, x1 = p[0], y1 = p[1], x2 = p[2], y2 = p[3];
      double lo, hi;  // (where the edge is within near of the column)
      if (std::fabs(x2 - x1) <= 4.0 * near) {
        lo = std::min(y1, y2);
        hi = std::max(y1, y2);
      } else {
        const double a = (std::max(std::min(x1, x2), x - near) - x1) / (x2 - x1);
        const double b = (std::min(std::max(x1, x2), x + near) - x1) / (x2 - x1);
        const double ya = y1 + a * (y2 - y1), yb = y1 + b * (y2 - y1);
        lo = std::min(ya, yb);
        hi = std::max(ya, yb);
      }
      for (int64_t j = std::lower_bound(ys, ys + m, lo - near) - ys; j < m && ys[j] <= hi + near; ++j) o[j] = 2;
      if ((x1 <= x) != (x2 <= x)) {
        const double y = y1 + (x - x1) / (x2 - x1) * (y2 - y1);
        ++flips[size_t(std::lower_bound(ys, ys + m, y) - ys)];
      }
    }
    int32_t odd = 0;
    for (int64_t j = 0; j < m; ++j) {
      odd ^= flips[size_t(j)] & 1;
      if (o[j] != 2) o[j] = uint8_t(odd);
    }
  }
}

}  // extern "C"

// --- footprint.py: whether the body lies in its space ---------------------------------------------------------------

namespace {

// m: closer to touching than this isn't said here (UNSURE), GEOS works it out exactly then
const double TOUCH = 1e-9;
enum Answer : uint8_t { NO = 0, YES = 1, UNSURE = 2 };

struct Edge { double x1, y1, x2, y2; };
struct Pt { double x, y; };

// The edges of an area, looked up by place.
// The side of the squares w by h m is looked at in: least, more where that'd be more than most of them.
double side_of(double w, double h, double least, double most) {
  return std::max({least, std::sqrt(w * h / most), std::max(w, h) / most});
}

class Area {
 public:
  Area(const double* e, int64_t count) {
    for (int64_t k = 0; k < count; ++k)
      if (e[4 * k] != e[4 * k + 2] || e[4 * k + 1] != e[4 * k + 3])
        edges_.push_back({e[4 * k], e[4 * k + 1], e[4 * k + 2], e[4 * k + 3]});
    x0_ = y0_ = std::numeric_limits<double>::infinity();
    double x1 = -x0_, y1 = -y0_;
    for (const Edge& g : edges_) {
      x0_ = std::min(x0_, std::min(g.x1, g.x2));
      y0_ = std::min(y0_, std::min(g.y1, g.y2));
      x1 = std::max(x1, std::max(g.x1, g.x2));
      y1 = std::max(y1, std::max(g.y1, g.y2));
    }
    if (edges_.empty()) x0_ = y0_ = x1 = y1 = 0.0;
    side_ = side_of(x1 - x0_, y1 - y0_, 0.2, 5e5);
    x0_ -= side_;
    y0_ -= side_;
    nx_ = int64_t((x1 - x0_) / side_) + 2;
    ny_ = int64_t((y1 - y0_) / side_) + 2;
    rows_.resize(size_t(ny_));
    cells_.resize(size_t(nx_ * ny_));
    for (size_t k = 0; k < edges_.size(); ++k) {
      const Edge& g = edges_[k];
      const int64_t a = row(std::min(g.y1, g.y2) - 1e-6), b = row(std::max(g.y1, g.y2) + 1e-6);
      for (int64_t j = std::max<int64_t>(a, 0); j <= std::min(b, ny_ - 1); ++j) {
        rows_[size_t(j)].push_back(int32_t(k));
        // (the columns the edge is in on this row)
        double lo = std::min(g.x1, g.x2), hi = std::max(g.x1, g.x2);
        if (std::fabs(g.y2 - g.y1) > 1e-6) {
          const double t1 = (y0_ + double(j) * side_ - 1e-6 - g.y1) / (g.y2 - g.y1);
          const double t2 = (y0_ + double(j + 1) * side_ + 1e-6 - g.y1) / (g.y2 - g.y1);
          const double u = g.x1 + std::min(std::max(t1, 0.0), 1.0) * (g.x2 - g.x1);
          const double v = g.x1 + std::min(std::max(t2, 0.0), 1.0) * (g.x2 - g.x1);
          lo = std::min(u, v);
          hi = std::max(u, v);
        }
        for (int64_t i = std::max<int64_t>(col(lo - 1e-6), 0); i <= std::min(col(hi + 1e-6), nx_ - 1); ++i)
          cells_[size_t(j * nx_ + i)].push_back(int32_t(k));
      }
    }
    mark_.assign(edges_.size(), 0);
  }

  // Whether (x, y) lies in it.
  Answer has(double x, double y) const {
    if (!(std::fabs(x) < 1e6 && std::fabs(y) < 1e6)) return UNSURE;
    const int64_t j = row(y);
    if (j < 0 || j >= ny_) return NO;
    bool in = false;
    for (int32_t k : rows_[size_t(j)]) {
      const Edge& g = edges_[size_t(k)];
      if (y < std::min(g.y1, g.y2) - TOUCH || y > std::max(g.y1, g.y2) + TOUCH) continue;
      if (x > std::max(g.x1, g.x2) + TOUCH) continue;  // (left of it)
      const double dx = g.x2 - g.x1, dy = g.y2 - g.y1, side = dx * (y - g.y1) - dy * (x - g.x1);
      if (x >= std::min(g.x1, g.x2) - TOUCH && std::fabs(side) <= 2.0 * TOUCH * std::hypot(dx, dy)) return UNSURE;
      if ((g.y1 <= y) != (g.y2 <= y) && (dy > 0.0) == (side > 0.0)) in = !in;
    }
    return in ? YES : NO;
  }

  // Whether all of the polygon p (corners one after the other) lies in it.
  Answer covers(const std::vector<Pt>& p) {
    const size_t n = p.size();
    double x0 = p[0].x, x1 = x0, y0 = p[0].y, y1 = y0;
    for (const Pt& q : p) {
      if (!(std::fabs(q.x) < 1e6 && std::fabs(q.y) < 1e6)) return UNSURE;
      x0 = std::min(x0, q.x);
      x1 = std::max(x1, q.x);
      y0 = std::min(y0, q.y);
      y1 = std::max(y1, q.y);
    }
    len_.resize(n);
    for (size_t i = 0; i < n; ++i) {
      const Pt &a = p[i], &b = p[(i + 1) % n];
      len_[i] = std::hypot(b.x - a.x, b.y - a.y);
      if (len_[i] < 1e-6) return UNSURE;
    }
    ++now_;
    bool unsure = false;
    for (int64_t j = std::max<int64_t>(row(y0 - 1e-6), 0); j <= std::min(row(y1 + 1e-6), ny_ - 1); ++j)
      for (int64_t i = std::max<int64_t>(col(x0 - 1e-6), 0); i <= std::min(col(x1 + 1e-6), nx_ - 1); ++i)
        for (int32_t k : cells_[size_t(j * nx_ + i)]) {
          if (mark_[size_t(k)] == now_) continue;
          mark_[size_t(k)] = now_;
          const Edge& g = edges_[size_t(k)];
          if (std::max(g.x1, g.x2) < x0 - TOUCH || std::min(g.x1, g.x2) > x1 + TOUCH ||
              std::max(g.y1, g.y2) < y0 - TOUCH || std::min(g.y1, g.y2) > y1 + TOUCH)
            continue;
          const double ex = g.x2 - g.x1, ey = g.y2 - g.y1, el = TOUCH * std::hypot(ex, ey);
          bool in = false;  // (the edge's first end in the polygon)
          for (size_t c = 0; c < n; ++c) {
            const Pt &a = p[c], &b = p[(c + 1) % n];
            const double dx = b.x - a.x, dy = b.y - a.y, dl = TOUCH * len_[c];
            const double s1 = dx * (g.y1 - a.y) - dy * (g.x1 - a.x), s2 = dx * (g.y2 - a.y) - dy * (g.x2 - a.x);
            if ((a.y <= g.y1) != (b.y <= g.y1) && (dy > 0.0) == (s1 > 0.0)) in = !in;
            if ((s1 > dl && s2 > dl) || (s1 < -dl && s2 < -dl)) continue;
            const double s3 = ex * (a.y - g.y1) - ey * (a.x - g.x1), s4 = ex * (b.y - g.y1) - ey * (b.x - g.x1);
            if ((s3 > el && s4 > el) || (s3 < -el && s4 < -el)) continue;
            if (std::fabs(s1) > dl && std::fabs(s2) > dl && std::fabs(s3) > el && std::fabs(s4) > el) return NO;
            unsure = true;
          }
          if (in && !unsure) return NO;  // (nothing of the polygon's edges touches it: a hole in the body)
        }
    return unsure ? UNSURE : has(p[0].x, p[0].y);
  }

  // Whether none of its edges is closer than r to (x, y).
  bool clear(double x, double y, double r) const {
    for (int64_t j = std::max<int64_t>(row(y - r), 0); j <= std::min(row(y + r), ny_ - 1); ++j)
      for (int64_t i = std::max<int64_t>(col(x - r), 0); i <= std::min(col(x + r), nx_ - 1); ++i)
        for (int32_t k : cells_[size_t(j * nx_ + i)]) {
          const Edge& g = edges_[size_t(k)];
          const double dx = g.x2 - g.x1, dy = g.y2 - g.y1;
          const double t = std::min(std::max(((x - g.x1) * dx + (y - g.y1) * dy) / (dx * dx + dy * dy), 0.0), 1.0);
          if (std::hypot(g.x1 + t * dx - x, g.y1 + t * dy - y) <= r) return false;
        }
    return true;
  }

  void bounds(double* b) const {
    b[0] = x0_;
    b[1] = y0_;
    b[2] = x0_ + double(nx_) * side_;
    b[3] = y0_ + double(ny_) * side_;
  }

  // Whether one of its edges is closer than r to (x, y), or as close.
  Answer near(double x, double y, double r) const {
    if (!(std::fabs(x) < 1e6 && std::fabs(y) < 1e6)) return UNSURE;
    const double far = r + TOUCH;
    bool unsure = false;
    for (int64_t j = std::max<int64_t>(row(y - far), 0); j <= std::min(row(y + far), ny_ - 1); ++j)
      for (int64_t i = std::max<int64_t>(col(x - far), 0); i <= std::min(col(x + far), nx_ - 1); ++i)
        for (int32_t k : cells_[size_t(j * nx_ + i)]) {
          const Edge& g = edges_[size_t(k)];
          const double dx = g.x2 - g.x1, dy = g.y2 - g.y1;
          const double t = std::min(std::max(((x - g.x1) * dx + (y - g.y1) * dy) / (dx * dx + dy * dy), 0.0), 1.0);
          const double d = std::hypot(g.x1 + t * dx - x, g.y1 + t * dy - y);
          if (d < r - TOUCH) return YES;
          unsure = unsure || d <= far;
        }
    return unsure ? UNSURE : NO;
  }

  // Whether the straight way from a to b lies in it.
  Answer covers(const Pt& a, const Pt& b) {
    const Answer over = crosses(a, b);
    return over == NO ? has(a.x, a.y) : over == YES ? NO : UNSURE;
  }

  // Whether any of the straight way from a to b lies in it.
  Answer meets(const Pt& a, const Pt& b) {
    const Answer over = crosses(a, b);
    return over == NO ? has(a.x, a.y) : over;
  }

  // Whether the straight way from a to b crosses one of its edges.
  Answer crosses(const Pt& a, const Pt& b) {
    const double dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy), dl = TOUCH * length;
    if (!(std::fabs(a.x) < 1e6 && std::fabs(a.y) < 1e6 && std::fabs(b.x) < 1e6 && std::fabs(b.y) < 1e6) ||
        length < 1e-6)
      return UNSURE;
    const double x0 = std::min(a.x, b.x) - TOUCH, x1 = std::max(a.x, b.x) + TOUCH;
    const double y0 = std::min(a.y, b.y) - TOUCH, y1 = std::max(a.y, b.y) + TOUCH;
    ++now_;
    bool unsure = false;
    for (int64_t j = std::max<int64_t>(row(y0 - 1e-6), 0); j <= std::min(row(y1 + 1e-6), ny_ - 1); ++j) {
      double lo = x0, hi = x1;  // (the columns it's in on this row)
      if (std::fabs(dy) > 1e-6) {
        const double t1 = std::min(std::max((y0_ + double(j) * side_ - 1e-6 - a.y) / dy, 0.0), 1.0);
        const double t2 = std::min(std::max((y0_ + double(j + 1) * side_ + 1e-6 - a.y) / dy, 0.0), 1.0);
        lo = std::min(a.x + t1 * dx, a.x + t2 * dx);
        hi = std::max(a.x + t1 * dx, a.x + t2 * dx);
      }
      for (int64_t i = std::max<int64_t>(col(lo - 1e-6), 0); i <= std::min(col(hi + 1e-6), nx_ - 1); ++i)
        for (int32_t k : cells_[size_t(j * nx_ + i)]) {
          if (mark_[size_t(k)] == now_) continue;
          mark_[size_t(k)] = now_;
          const Edge& g = edges_[size_t(k)];
          if (std::max(g.x1, g.x2) < x0 || std::min(g.x1, g.x2) > x1 || std::max(g.y1, g.y2) < y0 ||
              std::min(g.y1, g.y2) > y1)
            continue;
          const double ex = g.x2 - g.x1, ey = g.y2 - g.y1, el = TOUCH * std::hypot(ex, ey);
          const double s1 = dx * (g.y1 - a.y) - dy * (g.x1 - a.x), s2 = dx * (g.y2 - a.y) - dy * (g.x2 - a.x);
          if ((s1 > dl && s2 > dl) || (s1 < -dl && s2 < -dl)) continue;
          const double s3 = ex * (a.y - g.y1) - ey * (a.x - g.x1), s4 = ex * (b.y - g.y1) - ey * (b.x - g.x1);
          if ((s3 > el && s4 > el) || (s3 < -el && s4 < -el)) continue;
          if (std::fabs(s1) > dl && std::fabs(s2) > dl && std::fabs(s3) > el && std::fabs(s4) > el) return YES;
          unsure = true;
        }
    }
    return unsure ? UNSURE : NO;
  }

 private:
  double side_;  // of its squares, m
  int64_t row(double y) const { return int64_t(std::floor((y - y0_) / side_)); }
  int64_t col(double x) const { return int64_t(std::floor((x - x0_) / side_)); }
  std::vector<Edge> edges_;
  double x0_, y0_;
  int64_t nx_, ny_;
  std::vector<std::vector<int32_t>> rows_, cells_;
  std::vector<int64_t> mark_;
  int64_t now_ = 0;
  std::vector<double> len_;
};

// The convex hull of p (turning left), points on its sides left out.
std::vector<Pt> hull(std::vector<Pt> p) {
  std::sort(p.begin(), p.end(), [](const Pt& a, const Pt& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
  p.erase(std::unique(p.begin(), p.end(), [](const Pt& a, const Pt& b) {  // (the same place but for the rounding)
    return std::fabs(a.x - b.x) < 1e-12 && std::fabs(a.y - b.y) < 1e-12;
  }), p.end());
  std::vector<Pt> h(2 * p.size() + 1);
  size_t k = 0;
  auto left = [&](const Pt& c) {
    const Pt &a = h[k - 2], &b = h[k - 1];
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > 1e-14;
  };
  for (size_t i = 0; i < p.size(); ++i) {
    while (k >= 2 && !left(p[i])) --k;
    h[k++] = p[i];
  }
  for (size_t i = p.size() - 1, t = k + 1; i-- > 0;) {
    while (k >= t && !left(p[i])) --k;
    h[k++] = p[i];
  }
  h.resize(k > 1 ? k - 1 : k);
  return h;
}

// What an area says for all of a square of places at once: whatever way it faces, what's within r of there lies in it
// (YES), out of it (NO), or it depends (UNSURE); looked at when it's first asked about.
class Quick {
 public:
  Quick(const Area& area, double r) : area_(area) {
    area.bounds(b_);
    side_ = side_of(b_[2] - b_[0], b_[3] - b_[1], 0.1, 4e6);
    r_ = r + side_ * 0.7072 + 1e-6;
    nx_ = int64_t((b_[2] - b_[0]) / side_) + 1;
    ny_ = int64_t((b_[3] - b_[1]) / side_) + 1;
    known_.assign(size_t(nx_ * ny_), 3);
  }

  Answer operator()(double x, double y) {
    const double i = std::floor((x - b_[0]) / side_), j = std::floor((y - b_[1]) / side_);
    if (!(i >= 0.0 && j >= 0.0 && i < double(nx_) && j < double(ny_))) return UNSURE;
    uint8_t& k = known_[size_t(int64_t(j) * nx_ + int64_t(i))];
    if (k == 3) {
      const double cx = b_[0] + (i + 0.5) * side_, cy = b_[1] + (j + 0.5) * side_;
      k = area_.clear(cx, cy, r_) ? area_.has(cx, cy) : UNSURE;
    }
    return Answer(k);
  }

 private:
  double side_;  // of its squares, m
  const Area& area_;
  double r_, b_[4];
  int64_t nx_, ny_;
  std::vector<uint8_t> known_;
};

double reach_of(const std::vector<Pt>& p) {
  double r = 0.0;
  for (const Pt& q : p) r = std::max(r, std::hypot(q.x, q.y));
  return r;
}

struct Body {
  Area space;
  std::vector<Pt> corners;
  bool blade = false;
  Area over;  // the zone the blade's middle keeps out of
  double ahead = 0.0, left = 0.0, turn = 0.0;
  Quick fits, blades;
  std::vector<Pt> at;

  Body(const double* edges, int64_t count, const double* c, int32_t n, const double* zone, int64_t zones, double ahead,
       double left, double turn)
      : space(edges, count), corners(points(c, n)), blade(zones > 0), over(zone, zones), ahead(ahead), left(left),
        turn(turn), fits(space, reach_of(corners)), blades(over, std::hypot(ahead, left)) {}

  static std::vector<Pt> points(const double* c, int32_t n) {
    std::vector<Pt> p;
    for (int32_t k = 0; k < n; ++k) p.push_back({c[2 * k], c[2 * k + 1]});
    return p;
  }

  void place(double x, double y, double yaw, std::vector<Pt>& out) const {
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (const Pt& q : corners) out.push_back({x + c * q.x - s * q.y, y + s * q.x + c * q.y});
  }
};

// maneuvers.dubins' way with loops False from one pose to another: arc, straight, arc.
struct Way {
  double x, y, yaw, x1, y1, yaw1, r, s, arc, length, on;

  // YES, NO (there's none) or UNSURE. t: the two poses, the radius, how much it may turn at most
  Answer from(const double* t) {
    const double pi = 3.141592653589793;
    x = t[0], y = t[1], yaw = t[2], x1 = t[3], y1 = t[4], yaw1 = t[5], r = t[6];
    const double toward = (y1 - y) * std::cos(yaw) - (x1 - x) * std::sin(yaw);
    s = toward >= 0.0 ? 1.0 : -1.0;
    const double vx = (x1 - s * r * std::sin(yaw1)) - (x - s * r * std::sin(yaw));
    const double vy = (y1 + s * r * std::cos(yaw1)) - (y + s * r * std::cos(yaw));
    length = std::hypot(vx, vy);
    if (std::fabs(toward) < TOUCH || !(length > 1e-5)) return UNSURE;
    const double h = std::atan2(vy, vx);
    if (!round(s * (h - yaw), arc) || !round(s * (yaw1 - h), on)) return UNSURE;
    const double most = std::min(t[7], pi + 1e-6);
    if (std::fabs(arc + on - most) < TOUCH) return UNSURE;
    return arc + on < most ? YES : NO;
  }

  // Calls with(x, y, yaw) for each pose on it but the first and the last, the first arc's first; false: one said so.
  template <class With>
  Answer each(double step, With with) const {
    double px = x, py = y, h = yaw;
    for (int part = 0; part < 3; ++part) {
      const double turn = part == 0 ? arc : part == 2 ? on : 0.0;
      if (part != 1 && turn == 0.0) continue;
      double n = part == 1 ? length / step : std::max(turn / (10.0 * (3.141592653589793 / 180.0)), turn * r / step);
      n -= 1e-9;
      if (std::fabs(n - std::nearbyint(n)) < 1e-10 || n > 1e6) return UNSURE;
      const int64_t count = std::max<int64_t>(1, int64_t(std::ceil(n)));
      const double cx = px - s * r * std::sin(h), cy = py + s * r * std::cos(h), x0 = px, y0 = py, h0 = h;
      for (int64_t i = 1; i <= count; ++i) {
        const double f = double(i) / double(count);
        if (part == 1) {
          px = x0 + f * length * std::cos(h0);
          py = y0 + f * length * std::sin(h0);
        } else {
          h = h0 + s * turn * f;
          px = cx + s * r * std::sin(h);
          py = cy - s * r * std::cos(h);
        }
        if ((i < count || (part == 0 || (part == 1 && on > 0.0))) && !with(px, py, h)) return NO;
      }
    }
    return std::hypot(px - x1, py - y1) < 1e-6 ? YES : UNSURE;
  }

 private:
  // maneuvers._round_the_circle, false: too close to nothing or all round.
  bool round(double angle, double& got) const {
    const double two_pi = 2.0 * 3.141592653589793;
    got = std::fmod(angle, two_pi);
    if (got < 0.0) got += two_pi;
    if (got < 1e-10 || got > two_pi - 1e-10) {
      got = 0.0;
      return true;
    }
    return got * r > 1e-5 && got > 1e-8 && got < two_pi - 1e-8;
  }
};

}  // namespace

extern "C" {

void* mb_body_new(const double* edges, int64_t count, const double* corners, int32_t n, const double* over,
                  int64_t overs, double ahead, double left, double turn) {
  try {
    return new Body(edges, count, corners, n, over, overs, ahead, left, turn);
  } catch (const std::exception&) {  // (no memory: Python and GEOS then)
    return nullptr;
  }
}

void mb_body_free(void* b) { delete static_cast<Body*>(b); }

// For each pose (x, y, yaw) whether the body fits there and the blade's off its zone: 1, 0, 2 where it's too close to
// touching to say.
void mb_body_fit(void* body, const double* poses, int64_t n, uint8_t* out) {
  Body& b = *static_cast<Body*>(body);
  for (int64_t k = 0; k < n; ++k) {
    const double x = poses[3 * k], y = poses[3 * k + 1], yaw = poses[3 * k + 2];
    uint8_t got = b.fits(x, y);
    if (got == UNSURE) {
      b.at.clear();
      b.place(x, y, yaw, b.at);
      got = b.space.covers(b.at);
    }
    if (got != NO && b.blade && b.blades(x, y) != NO)
      for (int i = b.turn != 0.0 ? -1 : 0; i <= (b.turn != 0.0 ? 1 : 0) && got != NO; ++i) {
        const double c = std::cos(yaw + i * b.turn), s = std::sin(yaw + i * b.turn);
        const Answer in = b.over.has(x + b.ahead * c - b.left * s, y + b.ahead * s + b.left * c);
        if (in == YES) got = NO;
        if (in == UNSURE) got = UNSURE;
      }
    out[k] = got;
  }
}

// How many of the poses fit before the first that doesn't, -1 where that's too close to say.
int64_t mb_body_fitting(void* body, const double* poses, int64_t n) {
  for (int64_t k = 0; k < n; ++k) {
    uint8_t got;
    mb_body_fit(body, poses + 3 * k, 1, &got);
    if (got != YES) return got == NO ? k : -1;
  }
  return n;
}

// Whether the body (without the blade) fits turning on the spot at (x, y) from each of yaws to the next, anywhere from
// there to (dx, dy) back (hulls 0: at each of yaws there, no more): 1, 0, 2 as above.
int32_t mb_body_turns(void* body, double x, double y, const double* yaws, int64_t n, double dx, double dy,
                      int32_t hulls) {
  Body& b = *static_cast<Body*>(body);
  int32_t got = YES;
  for (int64_t k = 0; k < (hulls ? n - 1 : n); ++k) {
    b.at.clear();
    b.place(x, y, yaws[k], b.at);
    if (hulls) {
      b.place(x, y, yaws[k + 1], b.at);
      const size_t m = b.at.size();
      for (size_t i = 0; i < m; ++i) b.at.push_back({b.at[i].x - dx, b.at[i].y - dy});
    }
    const Answer in = b.space.covers(hulls ? hull(b.at) : b.at);
    if (in == NO) return NO;
    if (in == UNSURE) got = UNSURE;
  }
  return got;
}

// --- an area (native.Area): points and ways in it ------------------------------------------------------------------

void* mb_area_new(const double* edges, int64_t count) {
  try {
    return new Area(edges, count);
  } catch (const std::exception&) {  // (no memory: Python and GEOS then)
    return nullptr;
  }
}

void mb_area_free(void* a) { delete static_cast<Area*>(a); }

int32_t mb_area_has(void* area, double x, double y) { return static_cast<Area*>(area)->has(x, y); }

// Whether the way along the n points lies in it: 1, 0, 2 where it's too close to its edges to say.
int32_t mb_area_way(void* area, const double* pts, int64_t n) {
  Area& a = *static_cast<Area*>(area);
  int32_t got = YES;
  for (int64_t k = 0; k + 1 < n; ++k) {
    const Answer in = a.covers({pts[2 * k], pts[2 * k + 1]}, {pts[2 * k + 2], pts[2 * k + 3]});
    if (in == NO) return NO;
    if (in == UNSURE) got = UNSURE;
  }
  return got;
}

// Whether any of the way along the n points lies in it, answered like that.
int32_t mb_area_meets(void* area, const double* pts, int64_t n) {
  Area& a = *static_cast<Area*>(area);
  int32_t got = NO;
  for (int64_t k = 0; k + 1 < n; ++k) {
    const Answer in = a.meets({pts[2 * k], pts[2 * k + 1]}, {pts[2 * k + 2], pts[2 * k + 3]});
    if (in == YES) return YES;
    if (in == UNSURE) got = UNSURE;
  }
  return got;
}

// For each of the n points whether it's within r of the edges, answered like that.
void mb_area_near(void* area, const double* pts, int64_t n, double r, uint8_t* out) {
  const Area& a = *static_cast<Area*>(area);
  for (int64_t k = 0; k < n; ++k) out[k] = a.near(pts[2 * k], pts[2 * k + 1], r);
}

// The same as mb_area_way of the straight way from (x, y) to each of the n points.
void mb_area_ways(void* area, double x, double y, const double* pts, int64_t n, uint8_t* out) {
  Area& a = *static_cast<Area*>(area);
  for (int64_t k = 0; k < n; ++k) out[k] = a.covers({x, y}, {pts[2 * k], pts[2 * k + 1]});
}

// --- strokes.py: which points the blade gets to on lines ------------------------------------------------------------

// For each line (x1, y1, x2, y2, stride values apart) how many of the points q lie within half of it (by_line), for
// each point whether it does of any (any); either may be null.
void mb_near(const double* lines, int64_t n, int64_t stride, const double* q, int64_t m, double half, int64_t* by_line,
             uint8_t* any) {
  for (int64_t i = 0; i < n; ++i) {
    const double *l = lines + i * stride, ax = l[0], ay = l[1], dx = l[2] - ax, dy = l[3] - ay;
    const double nn = std::max(dx * dx + dy * dy, 1e-12), far = half + 1e-6;
    const double x0 = std::min(ax, l[2]) - far, x1 = std::max(ax, l[2]) + far;
    const double y0 = std::min(ay, l[3]) - far, y1 = std::max(ay, l[3]) + far;
    int64_t count = 0;
    for (int64_t k = 0; k < m; ++k) {
      const double x = q[2 * k], y = q[2 * k + 1];
      if (x < x0 || x > x1 || y < y0 || y > y1) continue;
      const double t = std::min(std::max(((x - ax) * dx + (y - ay) * dy) / nn, 0.0), 1.0);
      const double ex = x - ax - t * dx, ey = y - ay - t * dy;
      if (!(ex * ex + ey * ey <= half * half)) continue;
      ++count;
      if (any) any[k] = 1;
    }
    if (by_line) by_line[i] = count;
  }
}

// --- order.py --------------------------------------------------------------------------------------------------------

// best_order's moves: of n items, item i with first[i + 1] - first[i] ways (its first one way first[i] of all of them,
// total), start and end for each way, link[way * total + way] between them; order as it begins, `budget` tried at
// most. Into order and ways what it ends with.
void mb_order(int32_t n, const int32_t* first, const double* start, const double* end, const double* link,
              int64_t budget, int32_t* order, int32_t* ways) {
  const size_t total = size_t(first[n]);
  std::vector<double> cost, next;
  std::vector<int32_t> came(total);  // (for each way of an item the way of the one before)
  std::vector<int32_t> now(order, order + n), with(n), best_with(n), tried(n);
  auto solve = [&](const std::vector<int32_t>& o) -> double {
    cost.assign(start + first[o[0]], start + first[o[0] + 1]);
    for (int32_t q = 0; q + 1 < n; ++q) {
      const int32_t i = first[o[q]], j = first[o[q + 1]], many = first[o[q + 1] + 1] - j;
      next.resize(size_t(many));
      for (int32_t b = 0; b < many; ++b) {
        double least = cost[0] + link[size_t(i) * total + size_t(j + b)];
        int32_t from = 0;
        for (size_t a = 1; a < cost.size(); ++a) {
          const double c = cost[a] + link[(size_t(i) + a) * total + size_t(j + b)];
          if (c < least) {
            least = c;
            from = int32_t(a);
          }
        }
        next[size_t(b)] = least;
        came[size_t(j + b)] = from;
      }
      cost.swap(next);
    }
    const double* last = end + first[o[n - 1]];
    double least = cost[0] + last[0];
    int32_t way = 0;
    for (size_t b = 1; b < cost.size(); ++b)
      if (cost[b] + last[b] < least) {
        least = cost[b] + last[b];
        way = int32_t(b);
      }
    for (int32_t q = n - 1; q >= 0; --q) {
      with[size_t(q)] = way;
      if (q) way = came[size_t(first[o[size_t(q)]] + way)];
    }
    return least;
  };
  double best = solve(now);
  best_with = with;
  int64_t tries = 1;
  // (the order tried: whether it's another one, a better one)
  auto better = [&]() -> bool {
    if (tried == now) return false;
    ++tries;
    const double c = solve(tried);
    if (!(c < best - 1e-9)) return false;
    now = tried;
    best = c;
    best_with = with;
    return true;
  };
  for (bool improved = true; improved && tries < budget;) {
    improved = false;
    for (int32_t size = 1; size <= 3 && !improved; ++size)
      for (int32_t i = 0; i < n - size + 1 && !improved; ++i)
        for (int32_t j = 0; j < n - size + 1 && !improved && tries < budget; ++j) {
          if (j == i) continue;
          tried = now;
          tried.erase(tried.begin() + i, tried.begin() + i + size);
          tried.insert(tried.begin() + j, now.begin() + i, now.begin() + i + size);
          improved = better();
        }
    for (int32_t i = 0; i < n - 1 && !improved; ++i)
      for (int32_t j = i + 2; j < n + 1 && !improved && tries < budget; ++j) {
        tried = now;
        std::reverse(tried.begin() + i, tried.begin() + j);
        improved = better();
      }
  }
  std::copy(now.begin(), now.end(), order);
  std::copy(best_with.begin(), best_with.end(), ways);
}

// --- pursuit.py -----------------------------------------------------------------------------------------------------

// _Driver._step: the next pose (out) from (x, y, yaw): 1, 0 where there's none, 2 where it's too close to say.
int32_t mb_drive_step(void* body, void* inside, const double* grid, int32_t n, double step, int32_t ahead, double x,
                      double y, double yaw, double want, double* out) {
  const double pi = 3.141592653589793, two_pi = 2.0 * pi;
  int32_t got = 0;
  std::vector<double> turns;
  for (int round = 0; round < 2; ++round) {  // (want's alone first: mostly it's that one)
    if (round) {
      turns.assign(grid, grid + n);
      std::stable_sort(turns.begin(), turns.end(),
                       [want](double a, double b) { return std::fabs(a - want) < std::fabs(b - want); });
    } else {
      turns.assign(1, want);
    }
    for (double t : turns) {
      const double px = x + step * std::cos(yaw + 0.5 * t), py = y + step * std::sin(yaw + 0.5 * t);
      double h = std::fmod(yaw + t + pi, two_pi);
      if (h <= 0.0) h += two_pi;
      h -= pi;
      const Answer in = static_cast<Area*>(inside)->has(px, py);
      if (in == UNSURE) return UNSURE;
      if (in == NO) continue;
      const double c = std::cos(h), s = std::sin(h);
      int32_t fit = 0;
      for (; fit <= ahead; ++fit) {
        const double p[3] = {fit ? px + fit * step * c : px, fit ? py + fit * step * s : py, h};
        uint8_t one;
        mb_body_fit(body, p, 1, &one);
        if (one == UNSURE) return UNSURE;
        if (one == NO) break;
      }
      if (fit > ahead || (fit && !got)) {
        out[0] = px;
        out[1] = py;
        out[2] = h;
        got = 1;
      }
      if (fit > ahead) return 1;
    }
  }
  return got;
}

// legs: ax, ay, dx, dy, length squared, length, where it starts along the ring, each; cum: where each point is along it
void mb_project(const double* legs, const double* cum, int64_t n, double length, double x, double y, double u0,
                double span, double* out) {
  double best = std::numeric_limits<double>::infinity(), found = u0;
  const double lo = u0 - 0.25 * span, hi = u0 + span;
  const double offs[3] = {-length, 0.0, length};
  volatile double two = 2.0;  // (Python's ** is pow, now and then a bit off the product)
  for (double off : offs) {
    const int64_t a = std::max<int64_t>(0, (std::upper_bound(cum, cum + n + 1, lo - off) - cum) - 1);
    const int64_t b = std::min<int64_t>(n, (std::lower_bound(cum, cum + n + 1, hi - off) - cum) + 1);
    for (int64_t k = a; k < b; ++k) {
      const double* l = legs + 7 * k;
      double t = l[4] < 1e-18 ? 0.0 : ((x - l[0]) * l[2] + (y - l[1]) * l[3]) / l[4];
      if (!(0.0 < t && t < 1.0)) t = t >= 1.0 ? 1.0 : 0.0;
      const double d = std::pow(l[0] + t * l[2] - x, two) + std::pow(l[1] + t * l[3] - y, two);
      if (d < best) {
        const double u = l[6] + t * l[5] + off;
        if (lo <= u && u <= hi) {
          best = d;
          found = u;
        }
      }
    }
  }
  out[0] = found;
  out[1] = std::sqrt(best);
}


// --- loopfit.py: LoopFits._first_rounded -----------------------------------------------------------------------------

// The first of the n tries (two poses, radius, turning at most) whose way the body fits on in the area, n: none.
// sure: 0 where it's too close to say of that one.
int64_t mb_rounded(void* body, void* area, const double* tries, int64_t n, double step, int32_t* sure) {
  std::vector<double> pts;
  for (int64_t k = 0; k < n; ++k) {
    const double* t = tries + 8 * k;
    Way way;
    Answer got = way.from(t);
    if (got == YES) {
      bool unsure = false;
      auto fits = [&](double x, double y, double yaw) {
        const double p[3] = {x, y, yaw};
        uint8_t one;
        mb_body_fit(body, p, 1, &one);
        unsure |= one == UNSURE;
        pts.push_back(x);
        pts.push_back(y);
        return one != NO;
      };
      pts.assign({t[0], t[1]});
      got = way.each(step, fits);
      if (got != NO && !(fits(t[3], t[4], t[5]) && fits(t[0], t[1], t[2]))) got = NO;
      if (got != NO) {
        pts.resize(pts.size() - 2);  // (the first once more)
        const int32_t in = mb_area_way(area, pts.data(), int64_t(pts.size() / 2));
        got = in == NO ? NO : got == UNSURE || in == UNSURE || unsure ? UNSURE : YES;
      }
    }
    if (got != NO) {
      *sure = got == YES;
      return k;
    }
  }
  *sure = 1;
  return n;
}

// trace._chamfer: of the n straight ways (x, y, x, y) from `from` on the first the body fits on (facing along it) in
// area, or where that's too close to say, n: none. step: how far apart its poses are.
int64_t mb_chamfer(void* body, void* area, const double* ways, int64_t from, int64_t n, double step) {
  const Area& in = *static_cast<Area*>(area);
  for (int64_t k = from; k < n; ++k) {
    const double *w = ways + 4 * k, dx = w[2] - w[0], dy = w[3] - w[1];
    const double parts = std::hypot(dx, dy) / step, h = std::atan2(dy, dx);
    if (parts < 1.0 - 1e-6) continue;
    if (!(parts < 1e6) || std::fabs(parts - std::nearbyint(parts)) < 1e-6) return k;  // (how many: Python's to say)
    const int64_t many = int64_t(parts);
    bool fits = true;
    for (int64_t m = 0; m <= many && fits; ++m) {
      const double t = double(m) / double(many), p[3] = {w[0] + dx * t, w[1] + dy * t, h};
      uint8_t one;
      mb_body_fit(body, p, 1, &one);
      fits = one != NO && (m == 0 || in.has(p[0], p[1]) != NO);
    }
    if (fits) return k;
  }
  return n;
}

// --- drive.py: turning ----------------------------------------------------------------------------------------------

// Which of the poses (x, y, yaw) lie on a turn: the way turns by `least` at least within win before and after.
void mb_turning(const double* poses, int64_t n, double win, double eps, double least, uint8_t* out) {
  const double pi = 3.141592653589793, two_pi = 2.0 * pi;
  std::vector<double> s(size_t(n), 0.0), h(size_t(n), poses[2]);
  double turned = 0.0;
  for (int64_t k = 1; k < n; ++k) {
    const double *p = poses + 3 * (k - 1), *q = p + 3;
    s[size_t(k)] = s[size_t(k - 1)] + std::hypot(q[0] - p[0], q[1] - p[1]);
    double d = std::fmod(q[2] - p[2] + pi, two_pi);
    if (d < 0.0) d += two_pi;
    turned = k > 1 ? turned + (d - pi) : d - pi;
    h[size_t(k)] = poses[2] + turned;
  }
  for (int64_t k = 0; k < n; ++k) {
    const int64_t a = std::lower_bound(s.begin(), s.end(), s[size_t(k)] - win - eps) - s.begin();
    const int64_t b = std::upper_bound(s.begin(), s.end(), s[size_t(k)] + win + eps) - s.begin();
    const auto ends = std::minmax_element(h.begin() + a, h.begin() + b);
    out[k] = *ends.second - *ends.first >= least - eps;
  }
}

// --- maneuvers.py: lists of poses, made here (Python.h was there as this was built) ---------------------------------

// The Python it's built for (0x030d: 3.13), 0: none, these don't count then.
int32_t mb_python() {
#ifdef MB_PYTHON
  return PY_VERSION_HEX >> 16;
#else
  return 0;
#endif
}

#ifdef MB_PYTHON
// kind(x, y, yaw), kind a tuple with nothing of its own (mathutil.Pose2D).
static PyObject* pose(PyTypeObject* kind, double x, double y, double yaw) {
  PyObject* p = kind->tp_alloc(kind, 3);
  if (!p) return nullptr;
  const double v[3] = {x, y, yaw};
  for (int k = 0; k < 3; ++k) {
    PyObject* f = PyFloat_FromDouble(v[k]);
    if (!f) {
      Py_DECREF(p);
      return nullptr;
    }
    PyTuple_SET_ITEM(p, k, f);
  }
  return p;
}

// sample_arc's poses: round (cx, cy) sr off it (< 0: to the right), n + 1 of them from heading on, turning by turn.
PyObject* mb_arc(PyObject* kind, double cx, double cy, double sr, double heading, double turn, int64_t n) {
  const double pi = 3.141592653589793, two_pi = 2.0 * pi;
  PyObject* out = PyList_New(n + 1);
  for (int64_t i = 0; out && i <= n; ++i) {
    const double h = heading + turn * double(i) / double(n), a = std::fmod(h + pi, two_pi);
    PyObject* p = pose(reinterpret_cast<PyTypeObject*>(kind), cx + sr * std::sin(h), cy - sr * std::cos(h),
                       (a <= 0.0 ? a + two_pi : a) - pi);
    if (!p) Py_CLEAR(out);
    else PyList_SET_ITEM(out, i, p);
  }
  return out;
}

// sample_straight's: n + 1 from (x0, y0) to (x1, y1), all facing yaw.
PyObject* mb_straight(PyObject* kind, double x0, double y0, double x1, double y1, double yaw, int64_t n) {
  PyObject* out = PyList_New(n + 1);
  for (int64_t i = 0; out && i <= n; ++i) {
    PyObject* p = pose(reinterpret_cast<PyTypeObject*>(kind), x0 + (x1 - x0) * double(i) / double(n),
                       y0 + (y1 - y0) * double(i) / double(n), yaw);
    if (!p) Py_CLEAR(out);
    else PyList_SET_ITEM(out, i, p);
  }
  return out;
}

static bool place_of(PyObject* p, double* at, int count = 2) {
  for (int k = 0; k < count; ++k) {
    if (PyTuple_Check(p) && PyTuple_GET_SIZE(p) > k) {
      at[k] = PyFloat_AsDouble(PyTuple_GET_ITEM(p, k));
    } else {
      PyObject* f = PySequence_GetItem(p, k);
      if (!f) return false;
      at[k] = PyFloat_AsDouble(f);
      Py_DECREF(f);
    }
    if (at[k] == -1.0 && PyErr_Occurred()) return false;
  }
  return true;
}

// The first `count` numbers of each of a sequence of tuples, one after the other; false: a Python error.
static bool numbers_of(PyObject* rows, int count, std::vector<double>& out) {
  PyObject* seq = PySequence_Fast(rows, "a sequence");
  if (!seq) return false;
  const Py_ssize_t n = PySequence_Fast_GET_SIZE(seq);
  out.resize(size_t(n) * size_t(count));
  bool ok = true;
  for (Py_ssize_t k = 0; ok && k < n; ++k)
    ok = place_of(PySequence_Fast_GET_ITEM(seq, k), &out[size_t(k * count)], count);
  Py_DECREF(seq);
  return ok;
}

// mb_body_fit of a list of poses: a list of True and False, None where one is too close to say.
PyObject* mb_body_fits(void* body, PyObject* poses) {
  std::vector<double> p;
  if (!numbers_of(poses, 3, p)) return nullptr;
  std::vector<uint8_t> got(p.size() / 3);
  mb_body_fit(body, p.data(), int64_t(got.size()), got.data());
  if (std::find(got.begin(), got.end(), uint8_t(UNSURE)) != got.end()) Py_RETURN_NONE;
  PyObject* out = PyList_New(Py_ssize_t(got.size()));
  for (size_t k = 0; out && k < got.size(); ++k) {
    PyObject* one = got[k] == YES ? Py_True : Py_False;
    Py_INCREF(one);
    PyList_SET_ITEM(out, Py_ssize_t(k), one);
  }
  return out;
}

// mb_body_fitting of a list of poses, mb_area_way of a list of points.
int64_t mb_body_fitting_of(void* body, PyObject* poses) {
  std::vector<double> p;
  return numbers_of(poses, 3, p) ? mb_body_fitting(body, p.data(), int64_t(p.size() / 3)) : -1;
}

int32_t mb_area_way_of(void* area, PyObject* pts) {
  std::vector<double> p;
  return numbers_of(pts, 2, p) ? mb_area_way(area, p.data(), int64_t(p.size() / 2)) : 2;
}

// extend: poses put onto the list out, of two within `same` of each other the later one only.
PyObject* mb_extend(PyObject* out, PyObject* poses, double same) {
  PyObject* seq = PySequence_Fast(poses, "poses");
  if (!seq) return nullptr;
  double q[2], p[2];
  Py_ssize_t size = PyList_Size(out);
  bool some = size > 0, ok = size >= 0 && (!some || place_of(PyList_GET_ITEM(out, size - 1), q));
  for (Py_ssize_t k = 0; ok && k < PySequence_Fast_GET_SIZE(seq); ++k) {
    PyObject* o = PySequence_Fast_GET_ITEM(seq, k);
    ok = place_of(o, p);
    if (!ok) break;
    const double dx = some ? q[0] - p[0] : 0.0, dy = some ? q[1] - p[1] : 0.0;
    if (some && -same < dx && dx < same && -same < dy && dy < same) {
      Py_INCREF(o);
      ok = PyList_SetItem(out, PyList_GET_SIZE(out) - 1, o) == 0;
    } else {
      ok = PyList_Append(out, o) == 0;
    }
    some = true;
    q[0] = p[0];
    q[1] = p[1];
  }
  Py_DECREF(seq);
  if (!ok) return nullptr;
  Py_INCREF(out);
  return out;
}
#endif

}  // extern "C"
