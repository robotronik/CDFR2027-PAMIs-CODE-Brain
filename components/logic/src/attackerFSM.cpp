#include "logic/attackerFSM.hpp"

static move_t attackerWaitingPhase(Pami& pami) {
    return STOP;
}

static move_t attackerStablePhase(Pami& pami) {
    return STOP;
}

// TODO: reach the moat, then dodge late along it, away from the opposing defender
static move_t attackerAttackPhase(Pami& pami) {
    return STOP;
}

static move_t attackerFinished(Pami& pami) {
    return STOP;
}

move_t runAttackerFSM(phase_t phase, Pami& pami) {
    switch (phase) {
        case PHASE_WAITING:
            return attackerWaitingPhase(pami);
        case PHASE_STABLE:
            return attackerStablePhase(pami);
        case PHASE_ATTACK:
            return attackerAttackPhase(pami);
        case PHASE_FINISHED:
            return attackerFinished(pami);
    }
    return STOP;
}
