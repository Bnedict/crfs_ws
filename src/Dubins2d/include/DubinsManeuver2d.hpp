#ifndef DUBINS_MANEUVER_2D
#define DUBINS_MANEUVER_2D

#include <string>
#include <vector>
#include <limits> // 添加这一行
#include "Geometry.hpp"

struct DubinsStruct {
    double t, p, q, length;
    std::string caseType;
};

struct DubinsParams {
    double a, b, d, sa, ca, sb, cb;
};

class DubinsManeuver2d {
    State2d _qi, _qf;
    double _rhoMin;
    DubinsStruct _maneuver;

    void _generateManeuver(double minLength, bool disableCCC);
    static State2d _getPositionInSegment(double offset, const State2d& qi, char caseType);
    DubinsStruct _lsl(const DubinsParams& params) const;
    DubinsStruct _rsr(const DubinsParams& params) const;
    DubinsStruct _lsr(const DubinsParams& params) const;
    DubinsStruct _rsl(const DubinsParams& params) const;
    DubinsStruct _rlr(const DubinsParams& params) const;
    DubinsStruct _lrl(const DubinsParams& params) const;
    DubinsStruct _c() const;

    public:
        DubinsManeuver2d() = default;
        DubinsManeuver2d(const State2d& qi, const State2d& qf, const double rhoMin = 1, double minLength = -1, bool disableCCC = false)
            : _qi{qi}, _qf{qf}, _rhoMin{rhoMin}, _maneuver{0,0,0,std::numeric_limits<double>::infinity(), ""}
            { _generateManeuver(minLength, disableCCC); }
        double rhoMin() const { return _rhoMin; }
        const State2d& qi() const { return _qi; }
        const State2d& qf() const { return _qf; };
        const DubinsStruct& maneuver() const { return _maneuver; }
        void setManeuver(DubinsStruct maneuver) { _maneuver = maneuver; }

        State2d getCoordinatesAt(double offset) const;
        std::vector<State2d> getSamplingPoints(double res = 0.1) const;
};

#endif //DUBINS_MANEUVER_2D
