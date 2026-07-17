#include <assert.h>
#include <stdio.h>

#include "../applications/rtpa_home_protocol_state.h"

int main(void)
{
    unsigned int seen_current_in_progress = 0U;

    assert(rtpa_home_limit_transition(seen_current_in_progress, 2U) ==
           RTPA_HOME_LIMIT_UNCONFIRMED);
    assert(rtpa_home_limit_transition(seen_current_in_progress, 2U) ==
           RTPA_HOME_LIMIT_UNCONFIRMED);

    assert(rtpa_home_limit_transition(seen_current_in_progress, 0U) ==
           RTPA_HOME_LIMIT_IN_PROGRESS);
    seen_current_in_progress = 1U;
    assert(rtpa_home_limit_transition(seen_current_in_progress, 1U) ==
           RTPA_HOME_LIMIT_SUCCESS);

    assert(rtpa_home_limit_transition(0U, 1U) ==
           RTPA_HOME_LIMIT_UNCONFIRMED);
    assert(rtpa_home_limit_transition(1U, 2U) ==
           RTPA_HOME_LIMIT_FAILURE);

    puts("HOME 3BH command-correlation transition tests passed.");
    return 0;
}
