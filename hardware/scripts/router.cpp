// Small two-layer PCB router: every net is a tree grown with A* on a 0.25 mm grid, and nets that
// fight for space are ripped up and tried again with rising costs (the "PathFinder" method).
//   router < in.txt > out.txt      build: g++ -O2 -o router router.cpp
// in:  board W H | rule clearance edge viaR viaHoleR holeGap | net id width/2 | pad net layers(1 F,2 B,3) kind cx cy hw hh angle holeR
//      kind c = round (radius hw), r = rectangle, o = oval. net -1 = nobody's copper; hw 0 with holeR = plain hole.
#include <bits/stdc++.h>
using namespace std;
const double G = 0.25;
int NX, NY, N; double W, H, CLR, EDGE, VR, VHR, HGAP;
struct Pad { int net, lay; char k; double x, y, hw, hh, a, hr; };
const float FRONT = getenv("FRONT") ? atof(getenv("FRONT")) : 1.1f;   // front copper costs more: it stays mostly ground
vector<Pad> pads; map<int, double> netw; vector<double> types;           // radius of each kind of copper; last = via
double pd(const Pad& p, double x, double y) {
    double dx = x - p.x, dy = y - p.y;
    if (p.k == 'c') return max(0.0, hypot(dx, dy) - p.hw);
    double c = cos(p.a), s = sin(p.a), u = fabs(dx * c - dy * s) - p.hw, v = fabs(dx * s + dy * c) - p.hh;
    double r = p.k == 'o' ? min(p.hw, p.hh) : 0;                         // oval: round ends
    return max(0.0, hypot(max(u + r, 0.0), max(v + r, 0.0)) - r);
}
inline int id(int l, int x, int y) { return (l * NY + y) * NX + x; }
vector<vector<int>> mid;                  // like own, for the middle of the diagonal steps inside cell x..x+1, y..y+1
vector<vector<int>> own;                  // [type][node]: -1 free, -2 blocked, else only this net
vector<vector<unsigned char>> cnt;        // [type][node]: how many nets are too close
vector<float> hist_;
struct Net { int id, t; vector<vector<int>> pins; vector<array<int, 2>> edges; vector<vector<int>> halo; bool ok = false, late = false, whole = false; vector<int> nearNodes; };   // late = ground, joins last
void claim(int t, int n, int net, bool m = false) { int& o = m ? mid[t][n] : own[t][n]; if (o == -1) o = net < 0 ? -2 : net; else if (o != net) o = -2; }
vector<vector<pair<int, int>>> disc;      // offsets closer than a radius, by [a*T+b]
int main() {
    string w; vector<int> order; map<int, int> kind;
    while (cin >> w) {
        if (w == "board") cin >> W >> H;
        else if (w == "rule") cin >> CLR >> EDGE >> VR >> VHR >> HGAP;
        else if (w == "kind") { int i, k; cin >> i >> k; kind[i] = k; }     // 1 sensitive, 2 switching: these two keep apart where they can
        else if (w == "net") { int i; double r; cin >> i >> r; netw[i] = r; order.push_back(i); }
        else { Pad p; cin >> p.net >> p.lay >> p.k >> p.x >> p.y >> p.hw >> p.hh >> p.a >> p.hr; pads.push_back(p); }
    }
    NX = int(W / G) + 1; NY = int(H / G) + 1; N = NX * NY * 2;
    set<double> rs; for (auto& k : netw) rs.insert(k.second);
    types.assign(rs.begin(), rs.end()); types.push_back(VR); int T = types.size();
    own.assign(T, vector<int>(N, -1)); mid = own; cnt.assign(T, vector<unsigned char>(N, 0)); hist_.assign(N, 0);
    for (int t = 0; t < T; t++) {
        double m = EDGE + types[t];
        for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++)
            if (x * G < m || y * G < m || W - x * G < m || H - y * G < m) own[t][id(0, x, y)] = own[t][id(1, x, y)] = -2;
        for (auto& p : pads) {
            double R = max(hypot(p.hw, p.k == 'c' ? 0 : p.hh), p.hr) + types[t] + CLR + 1;
            for (int y = max(0, int((p.y - R) / G)); y <= min(NY - 1, int((p.y + R) / G)); y++)
                for (int x = max(0, int((p.x - R) / G)); x <= min(NX - 1, int((p.x + R) / G)); x++) {
                    double d = pd(p, x * G, y * G), h = hypot(x * G - p.x, y * G - p.y) - p.hr;
                    bool plain = p.hw == 0;
                    double xm = (x + 0.5) * G, ym = (y + 0.5) * G, dm = pd(p, xm, ym), hm = hypot(xm - p.x, ym - p.y) - p.hr;
                    for (int l = 0; l < 2; l++) {
                        if (!plain && (p.lay >> l & 1) && dm < types[t] + CLR + 0.03) claim(t, id(l, x, y), p.net, true);
                        if (plain && hm < types[t] + 0.35 - 1e-6) mid[t][id(l, x, y)] = -2;
                    }
                    for (int l = 0; l < 2; l++) {
                        if (!plain && (p.lay >> l & 1) && d < types[t] + CLR + 0.03) claim(t, id(l, x, y), p.net);
                        if (plain && h < types[t] + 0.35 - 1e-6) own[t][id(l, x, y)] = -2;
                        if (t == T - 1 && p.hr > 0 && h < VHR + HGAP - 1e-6) own[t][id(l, x, y)] = -2;
                        if (t == T - 1 && p.hr == 0 && d < VR + 0.05) own[t][id(l, x, y)] = -2;   // no via in an SMD pad
                    }
                }
        }
    }
    disc.resize(T * T);
    for (int a = 0; a < T; a++) for (int b = 0; b < T; b++) {
        double R = types[a] + types[b] + CLR; int k = int(R / G) + 1;
        for (int y = -k; y <= k; y++) for (int x = -k; x <= k; x++) if (hypot(x, y) * G < R - 1e-6) disc[a * T + b].push_back({x, y});
    }
    vector<vector<pair<int, int>>> diag[2]; diag[0].resize(T * T); diag[1].resize(T * T);   // the same around a step to (1, 1) or (1, -1)
    for (int a = 0; a < T; a++) for (int b = 0; b < T; b++) for (int s = 0; s < 2; s++) {
        double R = types[a] + types[b] + CLR; int k = int(R / G) + 2, sy = s ? -1 : 1;
        for (int y = -k; y <= k; y++) for (int x = -k; x <= k; x++) {
            double u = clamp((x + y * sy) / 2.0, 0.0, 1.0);
            if (hypot(x - u, y - u * sy) * G < R - 1e-6) diag[s][a * T + b].push_back({x, y});
        }
    }
    vector<Net> nets;
    for (int i : order) {
        Net n; n.id = i; n.t = find(types.begin(), types.end(), netw[i]) - types.begin(); n.halo.resize(T);
        for (auto& p : pads) if (p.net == i) {
            vector<int> v; Pad in = p; in.hw -= 0.12; in.hh -= 0.12;      // end well inside the pad
            double R = hypot(p.hw, p.hh) + G;
            for (int y = max(0, int((p.y - R) / G)); y <= min(NY - 1, int((p.y + R) / G)); y++)
                for (int x = max(0, int((p.x - R) / G)); x <= min(NX - 1, int((p.x + R) / G)); x++)
                    if (pd(in, x * G, y * G) < 1e-9) for (int l = 0; l < 2; l++) if (p.lay >> l & 1) v.push_back(id(l, x, y));
            if (v.empty()) { cerr << "pad without grid point, net " << i << endl; return 1; }
            n.pins.push_back(v);
        }
        if (n.pins.size() > 1) nets.push_back(n);
    }
    size_t most = 0; for (auto& n : nets) most = max(most, n.pins.size());
    for (auto& n : nets) n.late = n.pins.size() == most;
    bool all = false; int rounds = 0;
    auto xs = [&](int n) { return n % NX; }; auto ys = [&](int n) { return n / NX % NY; }; auto ls = [&](int n) { return n / NX / NY; };
    vector<int> stampv(N, 0); int stamp = 0;
    vector<float> g(N); vector<int> from(N), seen(N, 0), goal(N, 0); int run = 0;
    vector<int> soft[3]; for (auto& s : soft) s.assign(N, 0);     // how many sensitive / switching nets pass within 0.9 mm
    float APART = getenv("APART") ? atof(getenv("APART")) : 1.5f;
    auto spread = [&](Net& n, int by) {
        int k = kind.count(n.id) ? kind[n.id] : 0; if (!k) return;
        set<int> at; for (auto& e : n.edges) for (int m : e) at.insert(m);
        for (auto& p : n.pins) at.insert(p.begin(), p.end());
        set<int> hit; for (int m : at) for (int dy = -5; dy <= 5; dy++) for (int dx = -5; dx <= 5; dx++) if (dx * dx + dy * dy <= 27) {
            int a = xs(m) + dx, b = ys(m) + dy; if (a >= 0 && b >= 0 && a < NX && b < NY) hit.insert(id(ls(m), a, b)); }
        if (by > 0) { n.nearNodes.assign(hit.begin(), hit.end()); for (int m : n.nearNodes) soft[k][m]++; }
        else { for (int m : n.nearNodes) soft[k][m]--; n.nearNodes.clear(); }
    };
    auto setHalo = [&](Net& n) {
        spread(n, 1);
        for (int t = 0; t < T; t++) {
            stamp++; n.halo[t].clear();
            auto put = [&](int node, int ty, vector<pair<int, int>>* list = nullptr) {
                int x = xs(node), y = ys(node), l = ls(node);
                for (auto& o : list ? *list : disc[ty * T + t]) { int a = x + o.first, b = y + o.second; if (a < 0 || b < 0 || a >= NX || b >= NY) continue;
                    int m = id(l, a, b); if (stampv[m] != stamp) { stampv[m] = stamp; n.halo[t].push_back(m); } }
            };
            for (auto& e : n.edges) { bool via = ls(e[0]) != ls(e[1]);
                if (!via && xs(e[0]) != xs(e[1]) && ys(e[0]) != ys(e[1])) {
                    int a = e[0], b = e[1]; if (xs(a) > xs(b)) swap(a, b);
                    put(a, n.t, &diag[ys(b) < ys(a)][n.t * T + t]); continue;
                }
                put(e[0], via ? T - 1 : n.t); put(e[1], via ? T - 1 : n.t); }
            for (int m : n.halo[t]) cnt[t][m]++;
        }
    };
    auto clearHalo = [&](Net& n) { spread(n, -1); for (int t = 0; t < T; t++) { for (int m : n.halo[t]) cnt[t][m]--; n.halo[t].clear(); } n.edges.clear(); };
    double pres = 0.6; int best = 1e9; mt19937 rng(getenv("SEED") ? atoi(getenv("SEED")) : 1);
    int low = 1e9, since = 0, shakes = 0; int maxit = getenv("ITER") ? atoi(getenv("ITER")) : 250, left = 0;
    auto t0 = chrono::steady_clock::now(); double limit = getenv("SECS") ? atof(getenv("SECS")) : 50;
    vector<Net> bestNets; shuffle(nets.begin(), nets.end(), rng);
    bool warm = getenv("WARM");                                 // go on from an earlier result: only what is missing or collides moves
    vector<array<int, 2>> base; set<int> loose;
    if (warm) {
        ifstream f(getenv("WARM")); string line; map<int, Net*> by; for (auto& n : nets) by[n.id] = &n, n.ok = n.whole = true;
        while (getline(f, line)) {
            stringstream l(line); string k; int i; l >> k >> i; if (!by.count(i)) continue;
            Net& n = *by[i]; auto rd = [&] { double v; l >> v; return int(lround(v / G)); };
            if (k == "failed") n.ok = n.whole = false;
            if (k == "via") { int x = rd(), y = rd(); n.edges.push_back({id(0, x, y), id(1, x, y)}); }
            if (k == "seg") { int y; l >> y; int a = rd(), b = rd(), c = rd(), d = rd(), sx = (c > a) - (c < a), sy = (d > b) - (d < b);
                for (; a != c || b != d; a += sx, b += sy) n.edges.push_back({id(y, a, b), id(y, a + sx, b + sy)}); }
        }
        for (auto& n : nets) {
            if (n.late) {                                       // ground stays as it is, but for the pads at LOOSE="x y x y ..." that the pours do not reach
                stringstream l(getenv("LOOSE") ? getenv("LOOSE") : ""); double x, y; set<int> cut;
                while (l >> x >> y) for (size_t p = 0; p < n.pins.size(); p++) for (int m : n.pins[p]) if (hypot(xs(m) * G - x, ys(m) * G - y) < 0.2) { loose.insert(p); cut.insert(n.pins[p].begin(), n.pins[p].end()); }
                cerr << loose.size() << " loose ground pads" << endl;
                for (bool go = true; go;) { go = false; for (auto& e : n.edges) if (cut.count(e[0]) != cut.count(e[1])) { cut.insert(e[0]); cut.insert(e[1]); go = true; } }
                for (auto& e : n.edges) if (!cut.count(e[0])) base.push_back(e);
                n.edges = base; n.ok = loose.empty();
            }
            setHalo(n);
        }
        all = true; pres = 3;
    }
    for (int it = 0; it < maxit; it++) {
        for (auto& n : nets) {
            if (((it > 0 || warm) && n.ok) || (n.late && !all)) continue;
            clearHalo(n); n.ok = n.whole = true; int foe = kind.count(n.id) ? 3 - kind[n.id] : 0;
            vector<char> done(n.pins.size(), 0); int skipped = 0; vector<int> tree = n.pins[0]; done[0] = 1;
            if (warm && n.late) {
                tree.clear(); n.edges = base; for (auto& e : base) { tree.push_back(e[0]); tree.push_back(e[1]); }
                for (size_t p = 0; p < n.pins.size(); p++) { done[p] = !loose.count(p); if (done[p]) tree.insert(tree.end(), n.pins[p].begin(), n.pins[p].end()); }
            }
            for (size_t c = 1; c < n.pins.size(); c++) {
                if (find(done.begin(), done.end(), 0) == done.end()) break;
                run++; int gx0 = 1e9, gx1 = -1, gy0 = 1e9, gy1 = -1;
                for (size_t p = 0; p < n.pins.size(); p++) if (!done[p]) for (int m : n.pins[p]) { goal[m] = run * 1; gx0 = min(gx0, xs(m)); gx1 = max(gx1, xs(m)); gy0 = min(gy0, ys(m)); gy1 = max(gy1, ys(m)); }
                auto hh = [&](int m) { int dx = max({gx0 - xs(m), xs(m) - gx1, 0}), dy = max({gy0 - ys(m), ys(m) - gy1, 0}); return max(dx, dy) + 0.414f * min(dx, dy); };
                priority_queue<pair<float, int>, vector<pair<float, int>>, greater<>> q;
                for (int m : tree) { g[m] = 0; from[m] = -1; seen[m] = run; q.push({hh(m), m}); }
                int end = -1;
                while (!q.empty()) {
                    auto [f, m] = q.top(); q.pop(); if (f > g[m] + hh(m) + 1e-3) continue;
                    if (goal[m] == run) { end = m; break; }
                    int x = xs(m), y = ys(m), l = ls(m);
                    for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) if (dx || dy) {
                        int a = x + dx, b = y + dy; if (a < 0 || b < 0 || a >= NX || b >= NY) continue;
                        int k = id(l, a, b), o = own[n.t][k]; if (o != -1 && o != n.id) continue;
                        if (dx && dy) { int o2 = mid[n.t][id(l, min(x, a), min(y, b))]; if (o2 != -1 && o2 != n.id) continue; }
                        float step = (dx && dy ? 1.414f : 1.f) * ((l == 0 ? dy && !dx : dx && !dy) ? 1.25f : 1.f) * (l == 0 ? FRONT : 1.f);
                        float c2 = g[m] + step * (1 + hist_[k]) + pres * cnt[n.t][k] + (foe && soft[foe][k] ? APART * step : 0);
                        if (seen[k] != run || c2 < g[k] - 1e-4) { seen[k] = run; g[k] = c2; from[k] = m; q.push({c2 + hh(k), k}); }
                    }
                    int k = id(1 - l, x, y), v0 = own[T - 1][m], v1 = own[T - 1][k];
                    if ((v0 == -1 || v0 == n.id) && (v1 == -1 || v1 == n.id)) {
                        float c2 = g[m] + 12 + pres * 2 * (cnt[T - 1][m] + cnt[T - 1][k]) + hist_[k];
                        if (seen[k] != run || c2 < g[k] - 1e-4) { seen[k] = run; g[k] = c2; from[k] = m; q.push({c2 + hh(k), k}); }
                    }
                }
                if (end < 0) { if (it == 0) cerr << "no way at all for net " << n.id << endl; n.ok = n.whole = false; if (!n.late) break; for (size_t p = 0; p < n.pins.size(); p++) if (!done[p]) { done[p] = 1; skipped++; break; } continue; }
                for (size_t p = 0; p < n.pins.size(); p++) if (!done[p] && find(n.pins[p].begin(), n.pins[p].end(), end) != n.pins[p].end()) { done[p] = 1; tree.insert(tree.end(), n.pins[p].begin(), n.pins[p].end()); }
                for (int m = end; from[m] >= 0; m = from[m]) { n.edges.push_back({from[m], m}); tree.push_back(m); }
            }
            setHalo(n);
        }
        left = 0; rounds++;
        for (auto& n : nets) if (!n.late || all) {              // who still collides?
            bool bad = !n.ok;
            for (auto& e : n.edges) { bool via = ls(e[0]) != ls(e[1]); for (int m : e) { int t = via ? T - 1 : n.t;
                if (cnt[t][m] > 1) { bad = true; hist_[m] += 0.25f; } } }
            n.ok = !bad; left += bad;
        }
        int score = left + (all ? 0 : 1000);                    // with ground always beats without
        if (score < best) { best = score; bestNets = nets; }
        double used = chrono::duration<double>(chrono::steady_clock::now() - t0).count() / limit;
        if (left < low) low = left, since = it;
        if (left && it - since > (all ? 12 : 40)) {              // stuck: lift everything near the conflicts and some others, start gently
            vector<char> hot(N, 0);
            for (auto& n : nets) if (!n.ok) for (int m : n.halo[T - 1]) hot[m] = 1;
            for (auto& n : nets) if (n.ok && !n.late) {
                bool near = rng() % 25 == 0;
                for (auto& e : n.edges) if (hot[e[0]] || hot[id(1 - ls(e[0]), xs(e[0]), ys(e[0]))]) { near = true; break; }
                if (near) n.ok = false;
            }
            for (auto& h : hist_) h *= 0.5f;
            pres = 5; since = it; low = 1e9; shakes++;
        }
        if (it % 20 == 0) cerr << "round " << it << ": " << left << " nets in conflict" << endl;
        if (!all && (!left || (used > 0.6 && left <= 3))) { cerr << "round " << it << ": ground joins" << endl; all = true; low = 1e9; since = it; pres = max(2.0, pres * 0.3); continue; }
        if (!left) { cerr << "round " << it << ": done" << endl; break; }
        if (chrono::duration<double>(chrono::steady_clock::now() - t0).count() > limit) break;
        pres = min(pres * 1.15, 60.0); shuffle(nets.begin(), nets.end(), rng);
    }
    if (bestNets.empty() || best == int(1e9)) bestNets = nets;
    cerr << best << " nets left in conflict after " << rounds << " rounds, " << shakes << " shakes" << endl;
    // drop colliding nets one at a time (worst first) so that what is written is legal
    nets = bestNets; for (auto& c : cnt) fill(c.begin(), c.end(), 0); for (auto& s : soft) fill(s.begin(), s.end(), 0); for (auto& n : nets) setHalo(n);
    while (true) {
        int wi = -1, wc = 0;
        for (size_t i = 0; i < nets.size(); i++) { int c = 0; for (auto& e : nets[i].edges) { bool via = ls(e[0]) != ls(e[1]); for (int m : e) c += cnt[via ? T - 1 : nets[i].t][m] > 1; } if (c > wc) wc = c, wi = i; }
        if (wi < 0) break;
        // ground is poured as well: drop only its colliding pieces, whoever they collide with
        bool cut = false;
        for (auto& n : nets) if (n.late) {
            vector<array<int, 2>> keep;
            for (auto& e : n.edges) { bool via = ls(e[0]) != ls(e[1]), hit = false; for (int m : e) hit |= cnt[via ? T - 1 : n.t][m] > 1; if (!hit) keep.push_back(e); }
            if (keep.size() < n.edges.size()) { cut = true; cerr << "ground: " << n.edges.size() - keep.size() << " steps dropped" << endl; clearHalo(n); n.edges = keep; setHalo(n); }
        }
        if (cut) continue;
        cout << "failed " << nets[wi].id << "\n"; clearHalo(nets[wi]); nets[wi].whole = true;
    }
    for (auto& n : nets) if (!n.whole && !n.late) cout << "failed " << n.id << "\n";
    for (auto& n : nets) {
        map<int, vector<int>> adj;                              // merge straight runs
        for (auto& e : n.edges) if (ls(e[0]) != ls(e[1])) cout << "via " << n.id << " " << xs(e[0]) * G << " " << ys(e[0]) * G << "\n"; else { adj[e[0]].push_back(e[1]); adj[e[1]].push_back(e[0]); }
        auto dir = [&](int a, int b) { return make_pair(xs(b) - xs(a), ys(b) - ys(a)); };
        for (auto& e : n.edges) if (ls(e[0]) == ls(e[1])) {
            int a = e[0], b = e[1]; bool first = true;
            if (dir(a, b) < make_pair(0, 0)) swap(a, b);        // same direction whichever way it was found
            auto d = dir(a, b);
            for (int k : adj[a]) if (dir(k, a) == d) first = false;
            if (!first) continue;
            for (bool go = true; go;) { go = false; for (int k : adj[b]) if (dir(b, k) == d) { b = k; go = true; break; } }
            cout << "seg " << n.id << " " << ls(a) << " " << xs(a) * G << " " << ys(a) * G << " " << xs(b) * G << " " << ys(b) * G << "\n";
        }
    }
}
