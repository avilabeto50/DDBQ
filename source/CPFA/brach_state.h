#ifndef BRACH_STATE_H
#define BRACH_STATE_H

enum class BranchState{
    Departing,
    Searching,
    Returning,
    CirclingDepot,
    BranchHead,
    BranchMember,
    AtDepot,
    Bypassing
};

#endif