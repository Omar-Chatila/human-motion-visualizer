//=============================================================================
//
//   Exercise code for the lecture
//   "Computer Animation"
//   by Prof. Dr. Mario Botsch, TU Dortmund
//
//   Copyright (C)  Computer Graphics Group, TU Dortmund.
//
//=============================================================================

#include "BIM_file.h"
#include <iostream>


//=============================================================================


int mainss(int argc, char **argv) {
    // check command line arguments
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <input.bim>  <output.bim>\n\n";
        return EXIT_FAILURE;
    }


    // read BIM file
    bim::BIM_file file;
    if (!file.read(argv[1]))
        return EXIT_FAILURE;


    // delete target meshes of blendshapes
    for (size_t i = 0; i < file.blendshapes_.size(); ++i) {
        const bim::BIM_file::BIM_blendshapes &bim_bs = file.blendshapes_[i];
        for (size_t i = 0; i < bim_bs.target_ids_.size(); ++i) {
            auto mit = file.meshes_.find(bim_bs.target_ids_[i]);
            file.meshes_.erase(mit);
        }
    }


    // delete blendshapes
    file.blendshapes_.clear();


    // write BIM without blendshapes
    if (!file.write(argv[2]))
        return EXIT_FAILURE;


    return EXIT_SUCCESS;
}


//=============================================================================
