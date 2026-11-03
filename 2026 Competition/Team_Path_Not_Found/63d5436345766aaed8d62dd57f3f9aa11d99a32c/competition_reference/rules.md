# League of Robot Runners — Rules (official page, verbatim)

> Source: https://www.leagueofrobotrunners.org/rules
> Captured: 2026-07-01 (rendered from the JS site). Rules/pages may change — re-check before final submission.
> Site nav boilerplate and the live countdown have been stripped; body text is verbatim.

Competition Rules
Organisers, sponsors and competition advisers are not eligible to participate and cannot be involved in any way with the preparation of submissions from any competing team.
Judging of performance in the competition will be undertaken by the organisers.
Submissions to the competition (i.e., source codes) will be made public the end of the competition, after the announcement of results.
Submissions will be released, as indicated by each participant, under an open source license such as MIT, AGPL3, APACHE, BSD3, CC0, EPL, GPL3, GPL2, LGPL, MPL and CC-BY-NC. Alternative licenses, that share a similar open spirit, may be considered by the organisers upon request.
Participants cannot modify any start-kit implementation, except for files allowed for modification by competition instructions.
Participants cannot modify or interfere with any start-kit/system functionalities, such as, timing, input reading, output writing, and so on.
In any track that relies on one or more default components (including Scheduling, Execution, and Combined configurations that use defaults), participants must not manipulate shared environment, task, plan, or state data to distort the intended behaviour of those default components.
General disallowed behaviour: injecting, deleting, or rewriting internal data to force outcomes that are not produced through the official track APIs.
Scheduling example (disallowed): writing fake tasks or overwriting task data (e.g., env->task_pool) to redirect default planner motion.
Execution example (disallowed): tampering with planner/environment state to indirectly steer agent motion or bypass the intended planning/execution interface.
Allowed behaviour: returning outputs through the official APIs only (e.g., valid schedules for scheduler and valid plan-processing/command behaviour for executor).
Participants cannot interfere with, or othewise attempt to hijack or misappropriate, any part of the evaluation system/server functionalities.
All decisions taken by the organising committee are final.
Failure to abide by these rules may result in immediate disqualification.
These rules are subject to changes and ammendments at the discretion of the organisers.

If you have any questions about the interpretation or application of these rules, please contact the organisers: league-of-robot-runners [at] googlegroups.com.

Code of Conduct

Participants in the League of Robot Runners must abide at all times by the ICAPS code of conduct. This code applies to all electronic or in-person communications and interactions; with other participants and with the organisation committee. Failure to abide by the code of conduct may result in immediate disqualification. If you have observed or experienced behaviour that you feel is in breach of the code, please contact Daniel Harabor (daniel [dot] harabor [at] monash [dot] edu).