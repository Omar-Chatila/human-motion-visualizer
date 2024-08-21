### Title:

Comparing and Optimizing Geometric Distance Measures for Human-Motion Tracking

### Abstract

A brief summary of the aims, methods, results, and conclusions of your research.

### Table of Contents

### 1. **Introduction**

- **Background and Motivation**: Basically from proposal. HMT for VR, importance of high-quality alignments for classification
- **Objectives**: Clearly state the aims of the research.
- **Contributions**: Highlight the main contributions of your work.
- **Thesis Structure**: Provide a brief overview of each chapter.

### 2. **Fundamentals and Data Description** ✅

- **Motion Data Overview**: Description of ICSPACE motion files.  ✅
- **Data Preprocessing**: Steps taken to prepare data for analysis (e.g., quaternion normalization). How to create trajectories from motion files ✅
- **Trajectory Representation**: Mathematical Definitions of Quaternions, Euler Angles, Explanation of Joint Hierarchy, FFT definition and purpose as similarity measure, forward kinematics ✅
- Movement segment overlap: Definition of our metric(s) to evaluate alignment quality ✅
- **Distance Metrics**: Definitions and mathematical formulations of the metrics used (Distance functions for quaternions, euler angles, vectors ). Correlations, Intersection over Union, Approximating similarity measures using correlation (Ref-Literature) ✅

### 3. **Algorithm Description and Implementation**

- **Dynamic Time Warping (DTW) and Variants**: Detailed description of DTW and its variations (WDTW, SSC1_DTW, SSC2_DTW, LW_DTW, etc.). ✅
- **Other Algorithms**: Explanation of EDR, TWED, Frechet ✅,LC_Frechet ✅, LCSS, and others.
- **Implementation Details**: Pseudo-code and Complexity analysis ✅

### 4. **Software Tool for Visualization and Evaluation**

#### 4.1 Overview
- Description of the developed program. (UML-like schema portraying main components/layers)
- Purpose and functionality. (For testing, finding correct parameters and validation of implementation)

#### 4.2 User Interface
- Key features and options.
- Parameter settings and user customization.

#### 4.3 Data Parsing and Visualization
(Problably without parsing if it is already described in Chapter above)
- Parsing ICSPACE motion files.
- Trajectory representations (Quaternions, Euler angles, etc.).
- Animation of motion files.

#### 4.4 Algorithm Execution and Evaluation

- Execution of algorithms with user-defined parameters. (What is displayed and how is it calculated? 1-NN DTW, k-NN for matrices, segments, error plot etc)
- Visualization of alignment quality. (Classification Layer)
- Display of cost matrix and correlation results.

4.5 Use Cases and Examples**

- Examples of how the tool can be used to evaluate algorithms.

### 5. **Experimental Setup**

####  5.1 Methodology
####  5.2 Evaluation Metrics 
####  5.3 Experimental Setup
####  5.4 Optimization of Algorithm-specific Parameters
####  5.5 Results and Analysis 
####  5.6 Discussion 
####  5.7 Conclusion


### 6. Conclusion and Future Work**

- **Summary of Findings**: Recap the main results of the thesis.
- **Evaluation of results** (knowledge gaint wrt objectives)
- **Future Work**: Suggestions for further research.

### **References**

### Appendices

- **Additional Data and Code**: Include supplementary materials, detailed algorithms, and code snippets if necessary.