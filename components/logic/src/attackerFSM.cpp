#include "logic/attackerFSM.hpp"

static Move attackerWaitingPhase(Pami& pami) {
    return STOP;
}

static Move attackerStablePhase(Pami& pami) {
    return STOP;
}

// TODO: reach the moat, then dodge late along it, away from the opposing defender
static Move attackerAttackPhase(Pami& pami) {
    return STOP;
}

static Move attackerFinished(Pami& pami) {
    return STOP;
}

Move runAttackerFSM(Phase phase, Pami& pami) {
    switch (phase) {
        case Phase::Waiting:
            return attackerWaitingPhase(pami);
        case Phase::Stable:
            return attackerStablePhase(pami);
        case Phase::Attack:
            return attackerAttackPhase(pami);
        case Phase::Finished:
            return attackerFinished(pami);
    }
    return STOP;
}
