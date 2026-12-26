// Arranges the parts on the back of the board by simulated annealing: short connections, no overlaps.
//   placer SEED SECONDS < in.txt > out.txt        build: g++ -O3 -o placer placer.cpp
// in:  board W H | rect x0 y0 x1 y1 (keep out) | pin net x y (fixed pad) | weight net w
//      item name group npins, then 4 lines (one per rotation) "x0 y0 x1 y1  hx0 hy0 hx1 hy1  px py ..", then the nets of its pins
//      first box = part with its margin and name (may overlap a little), second = the part itself (may not)
// out: "total length overlap", then name x y rotation. From the mixer project, without its repeated channels.
#include <bits/stdc++.h>
using namespace std;
struct B { float a, b, c, d; };
struct Item { string name; int n; B box[4], hard[4]; vector<array<float, 2>> pin[4]; vector<int> net, nets; float x, y; int r; };
float W, H; vector<B> keep, now, nowh; vector<Item> it; vector<float> wt; vector<B> fix; vector<vector<array<int, 2>>> mem;
const float Q = 10; int GX, GY; vector<int> sat, sath;           // summed area of the keep-out zones, 0.1 mm grid
B at(const Item& i) { const B& b = i.box[i.r]; return {i.x + b.a, i.y + b.b, i.x + b.c, i.y + b.d}; }
B ath(const Item& i) { const B& b = i.hard[i.r]; return {i.x + b.a, i.y + b.b, i.x + b.c, i.y + b.d}; }
int covered(const vector<int>& t, const B& q) {
    int x0 = clamp(int(q.a * Q), 0, GX), x1 = clamp(int(q.c * Q), 0, GX), y0 = clamp(int(q.b * Q), 0, GY), y1 = clamp(int(q.d * Q), 0, GY);
    return t[y1 * (GX + 1) + x1] - t[y0 * (GX + 1) + x1] - t[y1 * (GX + 1) + x0] + t[y0 * (GX + 1) + x0];
}
inline float ov(const B& p, const B& q) {
    float w = min(p.c, q.c) - max(p.a, q.a), h = min(p.d, q.d) - max(p.b, q.b);
    return w > 0 && h > 0 ? w * h + 0.6f * min(w, h) + 0.2f : 0;
}
const float HARD = 5;
float crowd(int a) {
    const B q = now[a], qh = nowh[a]; const float m = 0.5f;
    float out = max(0.f, m - q.a) + max(0.f, q.c - W + m) + max(0.f, m - q.b) + max(0.f, q.d - H + m), s = out * 20 + (out > 0 ? 0.3f : 0);
    int k = covered(sat, q);
    if (k > 0) {
        s += k / (Q * Q) * 0.7f + 0.1f; k = covered(sath, qh);
        if (k > 0) s += HARD * (k / (Q * Q) * 1.5f + 0.5f);
    }
    for (size_t b = 0; b < now.size(); b++) {
        const B& p = now[b];
        if (p.a < q.c && p.c > q.a && p.b < q.d && p.d > q.b && (int)b != a) { s += 0.5f * ov(q, p); s += HARD * ov(qh, nowh[b]); }
    }
    return s;
}
float len(int n) {
    B f = fix[n];
    for (auto& m : mem[n]) { const Item& i = it[m[0]]; auto& p = i.pin[i.r][m[1]]; float x = i.x + p[0], y = i.y + p[1];
        f.a = min(f.a, x); f.b = min(f.b, y); f.c = max(f.c, x); f.d = max(f.d, y); }
    return f.c < f.a ? 0 : (f.c - f.a + f.d - f.b) * wt[n];
}
int main(int argc, char** argv) {
    mt19937 rng(atoi(argv[1])); double secs = atof(argv[2]); string w; int nn = 0;
    vector<array<float, 3>> fp, ws;
    while (cin >> w) {
        if (w == "board") cin >> W >> H;
        else if (w == "rect") { B r; cin >> r.a >> r.b >> r.c >> r.d; keep.push_back(r); }
        else if (w == "pin" || w == "weight") { array<float, 3> p{}; cin >> p[0] >> p[1]; if (w == "pin") cin >> p[2]; (w == "pin" ? fp : ws).push_back(p); nn = max(nn, int(p[0]) + 1); }
        else {
            Item i; int g; cin >> i.name >> g >> i.n;
            for (int r = 0; r < 4; r++) { B& b = i.box[r]; cin >> b.a >> b.b >> b.c >> b.d; B& h = i.hard[r]; cin >> h.a >> h.b >> h.c >> h.d; i.pin[r].resize(i.n); for (auto& p : i.pin[r]) cin >> p[0] >> p[1]; }
            i.net.resize(i.n); for (int& x : i.net) { cin >> x; nn = max(nn, x + 1); }
            it.push_back(i);
        }
    }
    GX = ceil(W * Q); GY = ceil(H * Q); vector<int> cell(GX * GY, 0); sat.assign((GX + 1) * (GY + 1), 0);
    for (auto& r : keep) for (int y = max(0, int(r.b * Q)); y < min(GY, int(r.d * Q)); y++) for (int x = max(0, int(r.a * Q)); x < min(GX, int(r.c * Q)); x++) cell[y * GX + x] = 1;
    for (int y = 0; y < GY; y++) for (int x = 0; x < GX; x++) sat[(y + 1) * (GX + 1) + x + 1] = cell[y * GX + x] + sat[y * (GX + 1) + x + 1] + sat[(y + 1) * (GX + 1) + x] - sat[y * (GX + 1) + x];
    sath = sat; fill(cell.begin(), cell.end(), 0);             // the same without the margin around the pads
    for (auto r : keep) { float g = 0.2f; for (int y = max(0, int((r.b + g) * Q)); y < min(GY, int((r.d - g) * Q)); y++) for (int x = max(0, int((r.a + g) * Q)); x < min(GX, int((r.c - g) * Q)); x++) cell[y * GX + x] = 1; }
    for (int y = 0; y < GY; y++) for (int x = 0; x < GX; x++) sath[(y + 1) * (GX + 1) + x + 1] = cell[y * GX + x] + sath[y * (GX + 1) + x + 1] + sath[(y + 1) * (GX + 1) + x] - sath[y * (GX + 1) + x];
    fix.assign(nn, {1e9f, 1e9f, -1e9f, -1e9f}); mem.resize(nn); wt.assign(nn, 1);
    for (auto& p : ws) wt[int(p[0])] = p[1];
    for (auto& p : fp) { B& f = fix[int(p[0])]; f.a = min(f.a, p[1]); f.c = max(f.c, p[1]); f.b = min(f.b, p[2]); f.d = max(f.d, p[2]); }
    auto U = [&](float a, float b) { return a + (b - a) * (rng() / 4294967296.f); };
    for (size_t a = 0; a < it.size(); a++) {
        Item& i = it[a]; i.r = rng() % 4; i.x = U(3, W - 3); i.y = U(3, H - 3); now.push_back(at(i)); nowh.push_back(ath(i)); set<int> s;
        for (int p = 0; p < i.n; p++) if (i.net[p] >= 0) { mem[i.net[p]].push_back({(int)a, p}); if (wt[i.net[p]] > 0) s.insert(i.net[p]); }
        i.nets.assign(s.begin(), s.end());
    }
    bool start = getenv("START");                               // go on from an earlier placement with small steps
    if (start) {
        ifstream f(getenv("START")); string n; float x, y; int r;
        while (f >> n >> x >> y >> r) for (size_t a = 0; a < it.size(); a++) if (it[a].name == n) { it[a].x = x; it[a].y = y; it[a].r = r / 90; now[a] = at(it[a]); nowh[a] = ath(it[a]); }
    }
    auto cost = [&](int a, float lam) { float s = 0; for (int n : it[a].nets) s += len(n); return s + lam * crowd(a); };
    auto t0 = chrono::steady_clock::now(); double f = 0, T0 = getenv("T0") ? atof(getenv("T0")) : start ? 1.5 : 40; float T = 1, lam = 1, rad = 1;
    for (long step = 0;; step++) {
        if (step % 256 == 0) {
            f = chrono::duration<double>(chrono::steady_clock::now() - t0).count() / secs; if (f >= 1) break;
            T = T0 * pow(0.05 / T0, f); lam = 3 + 30 * f + 200 * pow(f, 6); rad = 40 * pow(0.5 / 40, f); if (start) { lam = 40 + 200 * f; rad = 3 * pow(0.5 / 3, f); }
        }
        int a = rng() % it.size(), kind = rng() % 20; Item& i = it[a]; float x = i.x, y = i.y; int r = i.r; B n0 = now[a], h0 = nowh[a];
        if (kind < 4) {                                         // swap two parts
            int b = rng() % it.size(); if (a == b) continue;
            Item& j = it[b]; float u = j.x, v = j.y; int s = j.r; B m0 = now[b], g0 = nowh[b]; float c0 = cost(a, lam) + cost(b, lam);
            i.x = u; i.y = v; j.x = x; j.y = y; if (kind == 0) i.r = rng() % 4; else swap(i.r, j.r);
            now[a] = at(i); now[b] = at(j); nowh[a] = ath(i); nowh[b] = ath(j); float c1 = cost(a, lam) + cost(b, lam);
            if (c1 > c0 && U(0, 1) > exp((c0 - c1) / T)) { i.x = x; i.y = y; i.r = r; j.x = u; j.y = v; j.r = s; now[a] = n0; now[b] = m0; nowh[a] = h0; nowh[b] = g0; }
            continue;
        }
        float c0 = cost(a, lam);
        if (kind < 8) i.r = rng() % 4;
        if (kind >= 7) {                                        // near its place; sometimes anywhere, to get out of a trap
            float R = kind == 19 ? 100 : kind == 18 ? 10 : rad;
            i.x = round((x + U(-R, R)) * 4) / 4; i.y = round((y + U(-R, R)) * 4) / 4;
            if (i.x < 0 || i.x > W || i.y < 0 || i.y > H) { i.x = x; i.y = y; i.r = r; continue; }
        }
        now[a] = at(i); nowh[a] = ath(i); float c1 = cost(a, lam);
        if (c1 > c0 && U(0, 1) > exp((c0 - c1) / T)) { i.x = x; i.y = y; i.r = r; now[a] = n0; nowh[a] = h0; }
    }
    float L = 0, C = 0; for (int n = 0; n < nn; n++) L += len(n); for (size_t a = 0; a < it.size(); a++) C += crowd(a);
    float X = 0; for (size_t a = 0; a < it.size(); a++) { X += covered(sath, nowh[a]) / (Q * Q); for (size_t b = 0; b < a; b++) X += ov(nowh[a], nowh[b]); }
    cout << "total " << L << " " << C << " " << X << "\n";
    for (auto& i : it) cout << i.name << " " << i.x << " " << i.y << " " << i.r * 90 << "\n";
}
