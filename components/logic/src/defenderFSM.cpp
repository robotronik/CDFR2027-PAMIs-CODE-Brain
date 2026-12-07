#include "logic/defenderFSM.hpp"

static Move defenderWaitingPhase(Pami& pami) {
    return STOP;
}

// TODO: spot the opposing PAMIs in the stable
static Move defenderStablePhase(Pami& pami) {
    return STOP;
}

// TODO: pivot 85-90 s, intercept 90-95 s, arm deployed 95-100 s
static Move defenderAttackPhase(Pami& pami) {
    return STOP;
}

static Move defenderFinished(Pami& pami) {
    return STOP;
}

Move runDefenderFSM(Phase phase, Pami& pami) {
    switch (phase) {
        case Phase::Waiting:
            return defenderWaitingPhase(pami);
        case Phase::Stable:
            return defenderStablePhase(pami);
        case Phase::Attack:
            return defenderAttackPhase(pami);
        case Phase::Finished:
            return defenderFinished(pami);
    }
    return STOP;
}
