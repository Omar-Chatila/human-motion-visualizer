### 1. Define Evaluation Criteria  
  
- **Time Consumption**: Execution time of each algorithm.  
- **Space Requirements**: Memory usage.  
- **Correlation Between Scores**: Comparison of scores (alignment cost, longest subsequence, Frechet distance,  
  etc.).  
- **Overlap of Movement Segments**: Assessment of how well alignment algorithms align sequences using intersection of  
  union of the squat movement segments  
  
### 2. Data preparation  
  
To ensure meaningful movement segment scores, we only use motion-files where all 5 segments are present.  
  
- **Input Files**: 12 motion input files.  
- **Reference Files**: 12 reference files.  
  
### 3. Configure Parameters  
  
- **Trajectory Format**: Quaternions vs Euler Angles vs Translations.  
- **Normalization**: Normalized vs Not normalized  
- **Joints**: All joints vs subsets (not weighted) vs subsets/all joints weighted between [0:1].  
- **Distance Functions**: List of different distance functions.  
- **Alignment Algorithms**: DTW, DTW variants, Frechet matchings, etc.  
- **Metric Algorithms**: LCS, Frechet, Edit distance.  
  
### 4. Create a Benchmarking Framework  
  
- **Automation**:  
  - Script that executes each algorithm for each parameter for quality assessment  
  - Google-Benchmark script that measures time consumption  
  - Script that measures memory usage  
- **Logging**: Execution times, memory usage, scores, and costs. Output to CSV  
  
### 5. Execute Benchmarking  
  
#### Step-by-Step Procedure:  
  
1. **Initialization**:  
   - Load input and reference files.  
   - Set up a results data structure to store benchmarking results.  
  
2. **Loop Through Configurations**:  
   - For each trajectory format (Quaternions, Euler Angles, Translations):  
      - For datapoint format (normalized, not normalized)  
          - For each joint configuration (LowerBody, UpperBody, FullBody, MinimalEssential, Essential):  
              - For each distance function:  
                  - For each alignment algorithm:  
                      - For each metric algorithm:  
                          - Execute the algorithm with the current configuration.  
                          - Record the time consumption and memory usage.  
                          - Calculate correlation between scores.  
                          - Evaluate the overlap of movement segments.  
  
### 6. Analyze Results  
  
### 7. Report Findings  
  
### 8. Validate and Refine  
  
- **Cross-Validation**:  
- **Parameter Tuning**: