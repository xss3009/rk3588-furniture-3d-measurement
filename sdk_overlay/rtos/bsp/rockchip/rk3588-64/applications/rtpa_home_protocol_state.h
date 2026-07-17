#ifndef __RTPA_HOME_PROTOCOL_STATE_H__
#define __RTPA_HOME_PROTOCOL_STATE_H__

enum rtpa_home_limit_transition
{
    RTPA_HOME_LIMIT_UNCONFIRMED = 0,
    RTPA_HOME_LIMIT_IN_PROGRESS,
    RTPA_HOME_LIMIT_SUCCESS,
    RTPA_HOME_LIMIT_FAILURE,
};

static inline enum rtpa_home_limit_transition rtpa_home_limit_transition(
    unsigned int seen_current_in_progress,
    unsigned int limit_status)
{
    if (limit_status == 0U)
    {
        return RTPA_HOME_LIMIT_IN_PROGRESS;
    }
    if (!seen_current_in_progress)
    {
        return RTPA_HOME_LIMIT_UNCONFIRMED;
    }
    if (limit_status == 1U)
    {
        return RTPA_HOME_LIMIT_SUCCESS;
    }
    if (limit_status == 2U)
    {
        return RTPA_HOME_LIMIT_FAILURE;
    }
    return RTPA_HOME_LIMIT_UNCONFIRMED;
}

#endif
