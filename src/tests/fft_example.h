#ifndef FFT_EXAMPLE_H
#define FFT_EXAMPLE_H

#include <iostream>
#include <vector>
#include <complex>
#include <fftw3.h>

// Function to pad the sequence with zeros
inline std::vector<std::complex<double> > pad_sequence(const std::vector<std::complex<double> > &seq, int new_size) {
    std::vector<std::complex<double> > padded(new_size, 0);
    std::copy(seq.begin(), seq.end(), padded.begin());
    return padded;
}

inline int fft_example() {
    // Example sequences (replace with your data)
    std::vector<std::complex<double> > A = {1, 2, 3};
    std::vector<std::complex<double> > B = {4, 5, 6};
    int n = A.size();
    int padded_size = 2 * n;

    // Pad sequences with zeros
    A = pad_sequence(A, padded_size);
    B = pad_sequence(B, padded_size);

    // Allocate memory for FFTW
    fftw_complex *a = (fftw_complex *) fftw_malloc(sizeof(fftw_complex) * padded_size);
    fftw_complex *b = (fftw_complex *) fftw_malloc(sizeof(fftw_complex) * padded_size);
    fftw_complex *result = (fftw_complex *) fftw_malloc(sizeof(fftw_complex) * padded_size);

    // Copy data to fftw_complex arrays
    for (int i = 0; i < padded_size; ++i) {
        a[i][0] = A[i].real();
        a[i][1] = A[i].imag();
        b[i][0] = B[i].real();
        b[i][1] = B[i].imag();
    }

    // Create FFTW plans
    fftw_plan planA = fftw_plan_dft_1d(padded_size, a, a, FFTW_FORWARD, FFTW_ESTIMATE);
    fftw_plan planB = fftw_plan_dft_1d(padded_size, b, b, FFTW_FORWARD, FFTW_ESTIMATE);
    fftw_plan planResult = fftw_plan_dft_1d(padded_size, result, result, FFTW_BACKWARD, FFTW_ESTIMATE);

    // Execute FFT on both sequences
    fftw_execute(planA);
    fftw_execute(planB);

    // Multiply element-wise
    for (int i = 0; i < padded_size; ++i) {
        result[i][0] = a[i][0] * b[i][0] - a[i][1] * b[i][1]; // Real part
        result[i][1] = a[i][0] * b[i][1] + a[i][1] * b[i][0]; // Imaginary part
    }

    // Execute inverse FFT
    fftw_execute(planResult);

    // Normalize and print the result
    for (int i = 0; i < padded_size; ++i) {
        std::complex<double> c(result[i][0] / padded_size, result[i][1] / padded_size);
        std::cout << "result[" << i << "] = " << c << std::endl;
    }

    // Cleanup
    fftw_destroy_plan(planA);
    fftw_destroy_plan(planB);
    fftw_destroy_plan(planResult);
    fftw_free(a);
    fftw_free(b);
    fftw_free(result);

    return 0;
}


#endif //FFT_EXAMPLE_H
