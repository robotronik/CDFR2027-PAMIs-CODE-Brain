#include "logic/defenderFSM.hpp"

static move_t defenderWaitingPhase(Pami& pami) {
    return STOP;
}

// TODO: spot the opposing PAMIs in the stable
static move_t defenderStablePhase(Pami& pami) {
    return STOP;
}

// TODO: pivot 85-90 s, intercept 90-95 s, arm deployed 95-100 s
static move_t defenderAttackPhase(Pami& pami) {
    return STOP;
}

static move_t defenderFinished(Pami& pami) {
    return STOP;
}

move_t runDefenderFSM(phase_t phase, Pami& pami) {
    switch (phase) {
        case PHASE_WAITING:
            return defenderWaitingPhase(pami);
        case PHASE_STABLE:
            return defenderStablePhase(pami);
        case PHASE_ATTACK:
            return defenderAttackPhase(pami);
        case PHASE_FINISHED:
            return defenderFinished(pami);
    }
    return STOP;
}
