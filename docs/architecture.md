# Architecure

## Package Dependency Graph
```mermaid
graph TD
    QI[dyknow_qoi_interfaces <br/> Quality.msg <br/> QoITarget.msg <br/> StochasticQuality.msg <br/> AddQoITarget.srv <br/> ManagerMonitor.srv]

    EXT[external/dyknow <br/> ConfigurationManager <br/> ...]
    
    QM[dyknow_qoi_monitor <br/> ExtractorPluginBase <br/> MonitorNode <br/> QualityAggregator <br/> QualityExtractor <br/> QualityFilter <br/> QualitySpec]
    
    MGR[dyknow_qoi_manager <br/> BFSSearch <br/> ConfigurationManagerExtended <br/> ConfigurationPlannerBase <br/> ConfigurationPlannerCooldown <br/> EpisodeState <br/> PlanSearch]
    
    BU[dyknow_qoi_bringup <br/> main.launch.xml]

    USR[dyknow_user_custom_pkg <br/> ...]

    QI --> QM
    QI --> MGR
    EXT --> MGR
    QM --> MGR
    MGR --> BU
    MGR --> USR
    QM --> USR
    QI --> USR
    
```

## End-to-End Data Flow
```mermaid
sequenceDiagram
    participant T as Target CU
    participant Agg as QualityAggregator
    participant Ext as QualityExtractor
    participant Mgr as ConfigurationManagerExtended
    participant ES as EpisodeState
    participant P as ConfigurationPlannerBase <br/> E.g. Cooldown
    participant ENV as Environment

    Note over Agg: Tier 0: latency + throughput<br/>Tier 1/2: accuracy via extractor
    T->>Agg: Target Stream
    Note over Agg: Tier 0: Latency + Throughput
    Agg->>Ext: Target Stream
    Note over Ext: Tier 1/2: Extracted Accuracy
    Ext->>Agg: Accuracy
    Note over Agg: Creates Quality Observation
    Agg->>Mgr: Publish Quality.msg on topic /quality_observations



    Mgr->>ES: update_quality_observation()
    ES->>ES: Kalman update per target

    Note over Mgr: repair_timer fires (default 3 s)
    Mgr->>ES: begin_episode()

    Mgr->>P: optimise(targets, quality_specs, graph, matrix, episode_state)

    alt Quality within 2σ bounds
        P-->>Mgr: empty Change (skip)
    else Persistent failure detected
        P->>P: mark CU types as degraded
        P->>P: Strategy A: BFS on filtered graph
        P-->>Mgr: Change (switch to alternative CU)
    else Normal replan
        P->>P: Tier 1 BFS with de Leng cost
        P-->>Mgr: Change (cost-optimal plan)
    end

    Mgr->>Mgr: apply(change, environment_id)
    Mgr->>ENV: execute change
```

## Quality Monitor

### Quality Model

```mermaid
graph TD
    TS[Target Stream]
    T0[Tier 0 <br/> Latency / Throughput]
    T1[Tier 1 <br/> Forward Accuracy]
    T2[Tier 2 <br/> Extracted Accuracy]
    QM[Quality Message]

    TS --> T0
    TS --> T1
    TS --> T2
    T0 --> QM
    T1 --> QM
    T2 --> QM
```















