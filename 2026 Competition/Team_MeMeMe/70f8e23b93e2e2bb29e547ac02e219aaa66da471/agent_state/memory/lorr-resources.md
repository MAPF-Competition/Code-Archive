---
name: lorr-resources
description: "Links for the League of Robot Runners — repos, visualizer, benchmarks, past winners, community"
metadata: 
  node_type: memory
  type: reference
  originSessionId: 8517732b-251d-41c7-bd3b-5825a7b31d38
---

- Competition site: https://www.leagueofrobotrunners.org (React SPA; page content served as markdown from `/external_page/<file>.md`, e.g. `rules.md`, `evaluation.md` — plain fetch of routes returns an empty shell)
- Start-Kit: https://github.com/MAPF-Competition/Start-Kit — docs to read in order: README.md → Input_Output_Format.md → Prepare_Your_Submission.md → Debug_and_Visualise_Your_Planner.md; also Python_Interface.md, Evaluation_Environment.md, Working_with_Preprocessed_Data.md
- PlanViz visualizer: https://github.com/MAPF-Competition/PlanViz (`python3 script/run.py --map <map> --plan <output.json>`)
- Benchmark-Archive (past instances + best-known solutions + problem generator): https://github.com/MAPF-Competition/Benchmark-Archive
- Code-Archive (past winners' code): https://github.com/MAPF-Competition/Code-Archive
- 2023 winner (Team Pikachu): https://github.com/DiligentPanda/MAPF-LRR2023 ; 2024 winner was Team "No Man's Sky" (in Code-Archive)
- Past editions: https://2023.leagueofrobotrunners.org, https://2024.leagueofrobotrunners.org, expo25.leagueofrobotrunners.org
- Community: MAPF hub https://mapf.info, tracker http://tracker.pathfinding.ai, Discord https://discord.gg/CEYT4g4raR, contact league-of-robot-runners@googlegroups.com
- Papers: Stern et al. 2019 (arXiv:1906.08291, benchmarks); LoRR system paper https://openreview.net/pdf?id=mPmCnEHTvJ

Related: [[lorr-competition-overview]], [[lorr-startkit-interface]].
