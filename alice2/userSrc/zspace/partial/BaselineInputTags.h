// The native geometry solver reserves 1 and 2 for caps and accepts 3..6
// for walls. Keep the authored side ID on the input; translate only when
// calling an SDK routine with the narrower enumeration.
inline zIntArray solverFaceTags(zIntArray tags){
    for(int& t:tags)if(t>6)t=3;
    return tags;
}

inline void readBaselineInput(const std::filesystem::path& selected,USDdoc& doc,
                              zTsIO::SlicerUSDInput& input){
    auto real=doc.readIntArray("/Slicer_data","block:FaceTag");
    std::string error;
    if(!std::any_of(real.begin(),real.end(),[](int t){return t>6;})){
        if(!zTsIO::importUSD(selected.string(),input,&error))throw std::runtime_error(error);
        return;
    }
    // applyEdits creates an anonymous layer. The SDK importer only accepts
    // files, so export that copy to a private directory for this call.
    static std::atomic<unsigned long> serial{};
    std::filesystem::path folder;
    do{
        folder=std::filesystem::temp_directory_path()/("alice-v2-import-"+std::to_string(GetCurrentProcessId())
            +"-"+std::to_string(serial.fetch_add(1)));
    }while(!std::filesystem::create_directory(folder));
    const auto copy=folder/"solver.usda";
    struct Cleanup {
        std::filesystem::path file,dir;
        ~Cleanup(){std::error_code e;std::filesystem::remove(file,e);std::filesystem::remove(dir,e);}
    } cleanup{copy,folder};
    zUSDPrimEdit data;data.path="/Slicer_data";data.type="Scope";
    USDdoc::writeIntArray(data,"block:FaceTag",solverFaceTags(real));
    zUSDEdits edits;edits.prims.push_back(std::move(data));
    doc.applyEdits(edits);doc.save(copy.string());
    if(!zTsIO::importUSD(copy.string(),input,&error))throw std::runtime_error(error);
    input.FaceTags=std::move(real);
}
