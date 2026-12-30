// Dori — conservative, transactional map-export review.
#include <set>
#include "crossing_internal.h"

namespace lightning::crossing {
namespace {
using namespace detail;
void validate(const Track& poses, const std::vector<double>& time, const Scans& scans) {
    if (poses.empty() || time.size() != poses.size() || scans.size() != time.size())
        throw std::invalid_argument("Unpaired keyframes");
    size_t count = 0;
    for (size_t i = 0; i < poses.size(); ++i) {
        const auto& p = poses[i];
        if (!std::isfinite(time[i]) || (i && time[i] <= time[i - 1])) throw std::invalid_argument("Keyframe time");
        if (!p.p.allFinite() || p.p.cwiseAbs().maxCoeff() > 1.e6 || !p.q.coeffs().allFinite() ||
            std::abs(p.q.norm() - 1.) > 1.e-6)
            throw std::invalid_argument("Invalid pose");
        count += scans[i].size();
        if (scans[i].size() > 200000 || count > 20000000) throw std::range_error("Cloud size");
        for (const auto& v : scans[i])
            if (!v.allFinite()) throw std::invalid_argument("Invalid point");
    }
}
Edges choose(const Edges& all) {
    Edges ranked, selected;
    for (const auto& e : all)
        if (e.proposal) ranked.push_back(e);
    std::stable_sort(ranked.begin(), ranked.end(),
                     [](const auto& a, const auto& b) { return minimum(a.score) > minimum(b.score); });
    for (const auto& edge : ranked) {
        const auto conflict = [&](const auto& prev) {
            return std::abs(edge.ids.first - prev.ids.first) <= 28 || std::abs(edge.ids.second - prev.ids.second) <= 28;
        };
        if (std::none_of(selected.begin(), selected.end(), conflict)) selected.push_back(edge);
    }
    std::sort(selected.begin(), selected.end(),
              [](const auto& a, const auto& b) { return a.ids.second < b.ids.second; });
    return selected;
}

// No native loop survived. Demand repeated, mutually consistent evidence.
// Overlapping windows vote on a proposal, never on its number of factors.
void reconsider(Result& out, const Track& poses, const std::vector<double>& times, const Scans& scans,
                const History& graph) {
    auto skip = [&](const char* reason) { out.reason = reason; };
    const int n = static_cast<int>(poses.size());
    if (!graph.complete || graph.checks.size() < 2 || graph.checks.size() > 32 || !graph.accepted.empty() ||
        graph.reviewed != -1 || n > 1024)
        return skip("no bounded unverified history");
    validate(poses, times, scans);
    std::set<Pair> ids;
    for (auto [i, j] : graph.checks) {
        if (i < 0 || j >= n || i >= j || !ids.emplace(i, j).second) return skip("invalid history");
    }
    std::vector<size_t> possible;
    for (auto [i, j] : graph.checks) {
        auto& a = out.attempts.emplace_back();
        a.ids = {i, j};
        if (j - i <= 28) continue;
        if (j - i <= 56) {
            a.before = Measure(a.ids, poses, scans);
            continue;
        }
        a = Fit(a.ids, poses, scans);
        a.independent = Independent(a, poses, scans);
        if (a.independent) possible.push_back(out.attempts.size() - 1);
    }
    // One final view can confirm a pending query, never add a second factor.
    if (possible.size() == 1) {
        const auto& last = out.attempts[possible.front()];
        const auto terminal = [&](Pair p) { return p.second >= last.ids.second; };
        if (std::count_if(graph.checks.begin(), graph.checks.end(), terminal) == 1)
            ConfirmSuffix(last, poses, scans, out.suffix);
    }
    if (possible.size() < 2 && !out.suffix.confirmed) return skip("insufficient cross-fitted evidence");
    auto strength = [](const Attempt& z) {
        double m = minimum(z.score);
        for (const auto& f : z.folds) m = std::min({m, f.support[0], f.support[1]});
        return m;
    };
    auto best = possible.front();
    for (auto k : possible)
        if (strength(out.attempts[k]) > strength(out.attempts[best])) best = k;
    const auto& chosen = out.attempts[best];
    const auto [i, j] = chosen.ids;
    bool baseline = out.suffix.confirmed;
    for (auto k : possible) {
        if (k == best) continue;
        const auto& other = out.attempts[k];
        const auto [l, m] = other.ids;
        const Vec d = poses[m].p - poses[j].p;
        if (std::abs(i - l) > 28 || std::abs(j - m) > 28) return skip("multiple crossing groups");
        const double offset = (chosen.correction(d) - d - other.correction.p).norm();
        const double turn = logR(chosen.correction.q.conjugate() * other.correction.q).norm();
        if (offset > .35 || turn > 1.5 * rad) return skip("inconsistent neighboring checks");
        baseline = baseline || (std::abs(m - j) >= 3 && d.norm() >= 1.);
    }
    if (!baseline) return skip("no change of viewpoint");
    const int cut = i + 14;
    out.chosen.push_back({i, j});
    out.cut = cut;
    Track updated = Solve(poses, poses, {chosen}, cut, {}, out);
    bool ok =
        std::isfinite(out.worst_odom) && out.worst_odom <= 5. && out.loop_sigma.size() == 1 && out.loop_sigma[0] <= 5.;
    for (int k = 0; k < n; ++k) {
        const auto& x = updated[k];
        if (!x.p.allFinite() || !x.q.coeffs().allFinite() || std::abs(x.q.norm() - 1.) > 1.e-6)
            return skip("invalid solution");
        if (k <= cut && (poses[k].p != x.p || poses[k].q.coeffs() != x.q.coeffs())) return skip("fixed prefix changed");
        out.max_translation = std::max(out.max_translation, (x.p - poses[k].p).norm());
        out.max_rotation = std::max(out.max_rotation, logR(x.q * poses[k].q.conjugate()).norm());
    }
    if (!ok || out.max_translation > 20. || out.max_rotation > 14. * rad)
        return skip("correction outside motion bounds");
    for (auto& e : out.attempts) {
        if (e.ids.second - e.ids.first <= 28) continue;
        e.after = Measure(e.ids, updated, scans);
        const double a = minimum(e.before), b = minimum(e.after);
        e.protected_pair = a >= .15;
        e.preserved = !e.protected_pair || (b >= .15 && b + .05 >= a);
        ok = ok && e.preserved;
        if (e.independent) ok = ok && b >= .15 && gain(e.after, e.before) >= .10;
    }
    if (out.suffix.confirmed) {
        auto& terminal = out.suffix.terminal;
        terminal.after = Measure(terminal.ids, updated, scans);
        ok = ok && minimum(terminal.after) >= .15 && gain(terminal.after, terminal.before) >= .10;
    }
    if (!ok) return skip("crossing loses support");
    out.reason = "repeated cross-fitted registration";
    out.poses = std::move(updated);
}

bool validateSolution(Result& out, Track& updated, const Track& poses, const Scans& scans, const History& graph,
                      int cut) {
    const int n = int(poses.size());
    auto skip = [&](const char* reason) {
        out.reason = reason;
        return false;
    };
    bool valid = out.worst_odom <= 5.;
    for (double x : out.loop_sigma) valid = valid && x <= 5.;
    for (int i = 0; i < n; ++i) {
        const auto& x = updated[i];
        if (!x.p.allFinite() || !x.q.coeffs().allFinite() || std::abs(x.q.norm() - 1.) > 1.e-6)
            return skip("invalid solution");
        if (i <= cut && (poses[i].p != x.p || poses[i].q.coeffs() != x.q.coeffs())) return skip("fixed prefix changed");
        out.max_translation = std::max(out.max_translation, (x.p - poses[i].p).norm());
        out.max_rotation = std::max(out.max_rotation, logR(x.q * poses[i].q.conjugate()).norm());
    }
    valid = valid && out.max_translation <= 20. && out.max_rotation <= 14. * rad;
    bool preserved = true;
    for (auto& e : out.attempts) {
        e.after = Measure(e.ids, updated, scans);
        const double before = minimum(e.before), after = minimum(e.after);
        e.protected_pair =
            before >= .15 || std::find(graph.accepted.begin(), graph.accepted.end(), e.ids) != graph.accepted.end();
        e.preserved = !e.protected_pair || (after >= std::min(.15, before) && after + .05 >= before);
        preserved = preserved && e.preserved;
        if (std::find(out.chosen.begin(), out.chosen.end(), e.ids) != out.chosen.end())
            valid = valid && after >= .15 && gain(e.after, e.before) >= .10;
    }
    if (!valid) return skip("solution outside continuation bounds");
    if (!preserved) return skip("existing crossing loses support");
    out.reason = "bidirectional crossing review";
    out.poses = std::move(updated);
    return true;
}

void supplement(Result& out, const Track& poses, const Scans& scans, const Edges& selected, Edges observed,
                const Edges& anchors, const History& graph, Surfaces& original) {
    const int n = int(poses.size()), cut = out.cut;
    // Limit extra observations to a gap bracketed by trusted revisits.
    // No transform from a rejected proposal enters the solution.
    std::vector<Pair> gaps;
    int low = n, high = -1;
    for (const auto& e : observed) {
        low = std::min(low, e.ids.second);
        high = std::max(high, e.ids.second);
    }
    for (auto [a, b] : graph.checks) {
        if (b <= low || b >= high) continue;
        const auto nearby = [&](const auto& e) {
            return std::abs(a - e.ids.first) <= 28 || std::abs(b - e.ids.second) <= 28;
        };
        if (std::none_of(observed.begin(), observed.end(), nearby)) gaps.emplace_back(a, b);
    }

    if (gaps.size() < 2) return;
    std::sort(gaps.begin(), gaps.end(), [](const Pair& a, const Pair& b) { return a.second < b.second; });
    for (size_t k = 1; k < gaps.size(); ++k) {
        if (gaps[k].second - gaps[k - 1].second > 28) return;
    }
    if (gaps.back().second - gaps.front().second < 3) return;
    out.gap.considered = true;
    out.gap.step = "neighborhood";
    std::vector<unsigned char> movable(n, 0);
    for (auto [a, b] : gaps)
        for (int k = std::max(low + 1, b - 28); k <= std::min(high - 1, b + 28); ++k) movable[k] = 1;
    for (const auto& e : observed) {
        int j = e.ids.second;
        for (int k = std::max(cut + 1, j - 28); k <= std::min(n - 1, j + 28); ++k) movable[k] = 0;
    }
    for (const auto& pair : graph.checks) {
        Attempt neighborhood;
        neighborhood.ids = pair;
        observed.push_back(neighborhood);
    }
    Result trial;
    trial.chosen = out.chosen;
    trial.retained = out.retained;
    trial.attempts = out.attempts;
    trial.cut = cut;
    Surfaces geometry(poses, scans, selected, observed, cut);
    trial.reciprocal = geometry.pairs();
    if (!trial.reciprocal) return;
    out.gap.step = "initial-solve";
    Track updated = Solve(poses, poses, anchors, cut, {}, trial);
    Terms terms;
    for (int pass = 0; pass < 7; ++pass) {
        if (!geometry.update(updated, pass, terms, trial)) return;
        updated = Solve(poses, updated, anchors, cut, terms, trial);
    }
    // Only unsupported poses in this gap may change. Always preserve any
    // pose which contributed observations to the original solution.
    out.gap.step = "prior-support";
    const auto& control = out.poses;
    Result reevaluated;
    if (!original.update(control, 6, terms, reevaluated)) return;
    std::vector<unsigned char> open(n, 0);
    for (auto [a, b] : gaps)
        for (int j = std::max(low + 1, b - 28); j <= std::min(high - 1, b + 28); ++j) open[j] = 1;
    for (const auto& t : terms) open[t.frame] = 0;
    for (const auto& e : anchors) open[e.ids.second] = 0;
    for (int j = 0; j < n; ++j) {
        if (open[j]) continue;
        updated[j] = control[j];
        movable[j] = 0;
    }
    out.gap.step = "pinned-solve";
    for (int pass = 0; pass < 7; ++pass) {
        if (!geometry.update(updated, 6, terms, trial)) return;
        updated = Solve(poses, updated, anchors, cut, terms, trial, open);
    }
    out.gap.step = "structure";
    geometry.prepare(updated, scans, gaps, cut);
    for (int pass = 0; pass < 13; ++pass) {
        if (!geometry.update(updated, 6, terms, trial)) return;
        if (!geometry.addStructure(updated, pass, terms)) return;
        updated = Solve(poses, updated, anchors, cut, terms, trial, movable);
    }
    out.gap.step = "solution";
    if (!validateSolution(trial, updated, poses, scans, graph, cut)) return;
    out.gap.step = "existing-links";
    for (size_t i = 0; i < trial.attempts.size(); ++i) {
        double previous = minimum(out.attempts[i].after);
        double current = minimum(trial.attempts[i].after);
        if (previous >= .15 && (current < .15 || current + .05 < previous)) return;
    }
    out.gap.step = "cross-check";
    if (!Confirm(control, trial.poses, scans, gaps, cut, out.gap)) return;
    trial.gap = out.gap;
    trial.gap.accepted = true;
    trial.gap.step = "applied";
    trial.reason = "bidirectional crossing review with local confirmation";
    out = std::move(trial);
}

void evaluate(Result& out, const Track& poses, const std::vector<double>& time, const Scans& scans,
              const History& graph) {
    auto skip = [&](const char* reason) { out.reason = reason; };
    if (!graph.complete || graph.checks.empty() || graph.checks.size() > 64 || poses.size() > 20000)
        return skip("no bounded crossing set");
    const int n = static_cast<int>(poses.size());
    int lo = -1, hi = n;
    std::set<Pair> unique;
    for (const auto& ij : graph.checks) {
        const auto [i, j] = ij;
        if (i < 0 || i >= j || j >= n || !unique.insert(ij).second) return skip("invalid history");
        lo = std::max(lo, i);
        hi = std::min(hi, j);
    }
    int last = -1;
    for (const auto& p : graph.accepted) {
        if (!unique.count(p) || p.second <= last) return skip("incomplete native review list");
        last = p.second;
    }
    if (last < 0 || graph.reviewed < last || graph.reviewed >= n ||
        (graph.reviewed != last && (graph.reviewed - last < 16 || graph.reviewed - last > 48)))
        return skip("incomplete native review list");
    if (hi - lo <= 28) return skip("no separated pass boundary");
    const int cut = (lo + hi) / 2;
    if (n - cut - 1 > 512 || graph.checks.size() < 2) return skip("insufficient bounded crossing history");
    validate(poses, time, scans);
    out.cut = cut;
    for (auto ij : graph.checks) out.attempts.push_back(Fit(ij, poses, scans));
    const Edges selected = choose(out.attempts);
    for (const auto& e : selected) out.chosen.push_back(e.ids);
    if (selected.size() < 2 || selected.front().ids.second > graph.reviewed)
        return skip("no independent change to earlier submaps");
    if (selected.back().ids.second <= graph.reviewed) return skip("no continuation");

    // Existing independently supported observations remain anchors unless a
    // passing registration at the same crossing explicitly challenges them.
    Edges surfaces = selected, anchors = selected;
    for (const auto& p : graph.accepted) {
        auto it = std::find_if(out.attempts.begin(), out.attempts.end(), [&](const Attempt& a) { return a.ids == p; });
        if (it == out.attempts.end()) return skip("missing native link");
        if (minimum(it->before) < .15) continue;
        Attempt fixed;
        fixed.ids = p;
        surfaces.push_back(fixed);
        if (!it->proposal) {
            anchors.push_back(fixed);
            out.retained.push_back(p);
        }
    }
    Surfaces geometry(poses, scans, selected, surfaces, cut);
    out.reciprocal = geometry.pairs();
    if (!out.reciprocal) return skip("insufficient reciprocal samples");
    Track updated = Solve(poses, poses, anchors, cut, {}, out);
    Terms terms;
    for (int iteration = 0; iteration < 7; ++iteration) {
        if (!geometry.update(updated, iteration, terms, out)) return skip("insufficient supporting surfaces");
        updated = Solve(poses, updated, anchors, cut, terms, out);
    }
    if (!validateSolution(out, updated, poses, scans, graph, cut)) return;
    try {
        supplement(out, poses, scans, selected, surfaces, anchors, graph, geometry);
    } catch (const std::exception&) {
        // The validated original remains intact on any optional failure.
        out.gap.accepted = false;
        out.gap.step = "exception";
    }
    try {
        Balance(out, poses, scans, selected, geometry);
    } catch (const std::exception&) {
        out.balance.accepted = false;
        out.balance.step = "exception";
    }
}
}  // namespace
Result Review(const Track& poses, const std::vector<double>& stamps, const Scans& scans, const History& graph) {
    Result result;
    try {
        if (graph.accepted.empty() && !graph.checks.empty()) reconsider(result, poses, stamps, scans, graph);
        else
            evaluate(result, poses, stamps, scans, graph);
    } catch (const std::exception& e) {
        result.poses.clear();
        result.reason = std::string("rejected: ") + e.what();
    }
    return result;
}
}  // namespace lightning::crossing
