#include <cassert>
#include <fstream>
#include <sstream>
#include <string>

int main(int argc, char **argv) {
    assert(argc == 2);
    std::ifstream input(argv[1]);
    assert(input.good());
    std::ostringstream buffer;
    buffer << input.rdbuf();
    const std::string source = buffer.str();

    const size_t color_start = source.find("color_stream_.start()");
    const size_t optional_depth_open = source.find("try_open_depth()");
    assert(color_start != std::string::npos);
    assert(optional_depth_open != std::string::npos);
    assert(color_start < optional_depth_open);

    assert(source.find("read_depth_nonblocking") != std::string::npos);
    assert(source.find("waitForAnyStream(streams, 1, &changed_index, 0)") != std::string::npos);
    assert(source.find("DepthReadResult::NotReady") != std::string::npos);
    assert(source.find("DepthReadResult::Error") != std::string::npos);

    assert(source.find("\\\"depth_state\\\"") != std::string::npos);
    assert(source.find("\\\"depth_available\\\"") != std::string::npos);
    assert(source.find("\\\"depth_read_error_count\\\"") != std::string::npos);
    assert(source.find("\\\"depth_last_status\\\"") != std::string::npos);
    assert(source.find("\\\"depth_last_error\\\"") != std::string::npos);
    return 0;
}
