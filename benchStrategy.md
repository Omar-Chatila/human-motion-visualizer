To systematically compare and evaluate algorithms, parameters, and distance measures for your thesis on geometric
distance measures for human-motion tracking, you can follow this structured approach:

### 1. Define Evaluation Criteria

- **Time Consumption**: Measure the execution time of each algorithm.
- **Space Requirements**: Track memory usage.
- **Correlation Between Scores**: Calculate and compare scores (alignment score, longest subsequence, Frechet distance,
  etc.).
- **Overlap of Movement Segments**: Assess how well alignment algorithms align sequences to ensure segments overlap.

### 2. Prepare the Data

- **Input Files**: 80 motion input files.
- **Reference Files**: 16 reference files.

### 3. Configure Parameters

- **Trajectory Format**: Quaternions vs Translations.
- **Joints**: All joints vs subset (not weighted) vs subset/all joints weighted between [0:1].
- **Distance Functions**: List different distance functions.
- **Alignment Algorithms**: DTW, DTW variants, Frechet matchings, etc.
- **Metric Algorithms**: LCS, Frechet, Edit distance.

### 4. Create a Benchmarking Framework

- **Automation**: Use scripts to automate the benchmarking process.
- **Logging**: Log execution times, memory usage, scores, and alignment quality.

### 5. Execute Benchmarking

#### Step-by-Step Procedure:

1. **Initialization**:
    - Load input and reference files.
    - Set up a results data structure to store benchmarking results.

2. **Loop Through Configurations**:
    - For each trajectory format (Quaternions, Translations):
        - For each joint configuration (all joints, subset not weighted, subset/all joints weighted):
            - For each distance function:
                - For each alignment algorithm:
                    - For each metric algorithm:
                        - Execute the algorithm with the current configuration.
                        - Record the time consumption and memory usage.
                        - Calculate correlation between scores.
                        - Evaluate the overlap of movement segments.

#### Example Pseudocode:

```python
results = []

for trajectory_format in ['quaternions', 'translations']:
    for joint_config in ['all', 'subset_not_weighted', 'subset_weighted']:
        for distance_function in distance_functions:
            for alignment_algorithm in alignment_algorithms:
                for metric_algorithm in metric_algorithms:
                    start_time = time.time()
                    memory_start = memory_usage()

                    score, alignment, segment_overlap = run_algorithm(
                        input_files, reference_files, trajectory_format, joint_config,
                        distance_function, alignment_algorithm, metric_algorithm)

                    time_consumption = time.time() - start_time
                    memory_end = memory_usage()
                    memory_usage_diff = memory_end - memory_start

                    result = {
                        'trajectory_format': trajectory_format,
                        'joint_config': joint_config,
                        'distance_function': distance_function,
                        'alignment_algorithm': alignment_algorithm,
                        'metric_algorithm': metric_algorithm,
                        'time_consumption': time_consumption,
                        'memory_usage': memory_usage_diff,
                        'score': score,
                        'alignment': alignment,
                        'segment_overlap': segment_overlap
                    }

                    results.append(result)

# Save results to file or database
save_results(results)
```

### 6. Analyze Results

- **Aggregate Results**: Collect and aggregate the results.
- **Visualization**: Use plots to visualize time consumption, memory usage, and score correlations.
- **Statistical Analysis**: Apply statistical methods to analyze the significance of results.

### 7. Report Findings

- **Document Benchmarking Process**: Clearly describe the process, configurations, and criteria.
- **Present Results**: Use tables, graphs, and charts to present your findings.
- **Discuss Implications**: Interpret the results and discuss their implications for human-motion tracking.

### 8. Validate and Refine

- **Cross-Validation**: Use cross-validation techniques to ensure robustness of results.
- **Parameter Tuning**: Adjust parameters based on initial findings to optimize performance.

By following this systematic approach, you can effectively compare and evaluate different algorithms, parameters, and
distance measures, leading to comprehensive and insightful conclusions in your thesis.