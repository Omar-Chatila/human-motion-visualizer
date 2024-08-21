## 1. Finding optimal algorithm parameters
#### For DTW variants / alignment algorithms: 
- use parameters that yield highest Segment score (how well movement segments align between input and ref trajectories)
#### For LCSS/ Edit-distance etc 
 - that don't have segment scores: use parameters where value (edit distance / longest sub-sequence) correlate best with the best alignment algorithm (best segment score)
### 2. Finding best joint-subsets
filtering by best parameters determined in 1., determine which subset yields best segment score (cost irrelevant here because lower joint count yields lower cost anyway)
### 3. Weight selection
Run analysis script again but now with best Algorithm parameters and best subset. on this subset (or best 2) apply **`different weighting profiles`** on joints (while step 3 is just joint selection (bool), this step applies floats from 0 to 1)
### 4. Distance Functions
On new Table: Evaluate differences between **`distance functions`** (find best). Compare using segment score 
### 5. Algorithms evaluation
Calculate Correlation matrix to evaluate quality of **`Algorithms`** (with all optimal parameters determined in 1. - 4. ) compared to each other. Correlations between costs (costs of alignment / Edit-distance / LCSS etc.)
### 6. Standardized or not
Standardized Data points or not: Do step 5 with standardized data and original data
### 7. Trajectory format
Do steps 1 - 7 but for the other Trajectory format (Quaternions vs Translates)


## Further details
### 1. Optimal Algorithm parameters

#### Find best parameters
- Group by {input, ref} pairs and filter by algorithm and sort by highest score. Extract a range for each group. compare to other groups
#### Cross-Validation
1. **Splitting the data**: Divide 60 input files into several folds. With 5-fold cross-validation, split the 60 input files into 5 groups (each with 12 files).
2. **Training and Testing**: For each fold, use one group as the test set and the remaining groups as the training set. Find the optimal parameters using the training set and then evaluate these parameters on the test set.
3. **Repeating**: Repeat the process for each fold so that each group is used as the test set once.
4. **Averaging**: Calculate the average performance across all folds. This gives a more reliable estimate of the parameters' performance.
### 2.  Finding best joint-subsets
Use a systematic approach, such as incremental feature selection or backward elimination, to find the best joint subsets.
Consider the trade-off between computational complexity and segment score improvement when selecting the best subsets.
### 3 .Different Weighting Profiles
- Define clear range and step size, range [0, 1] and 0.1 increments
- Grid search or random search to determine best profiles systematically
- Impact of weighting on the interpretability and practical application of the results.
### 4. Distance Functions
- Statistical tests to determine if differences in segment scores between distance functions are significant.
- Evaluate if there is one best distance function or algorithm or datatype-specific distance function
### 5. Algorithms
- Use cross validation again
- Different correlation metrics (Pearson vs Spearman)
