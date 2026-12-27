#include <cereal/archives/binary.hpp>
#include <cereal/archives/xml.hpp>
#include <tesseract/command_language/cereal_serialization.h>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace tp = tesseract::command_language;
namespace tc = tesseract::common;

namespace
{
// Diagnostic rows on stdout let pytest compare the C++ traversal with the Python original.
void printFrames(const tc::ManipulatorInfo& info)
{
  std::cout << '\t' << info.manipulator << '\t' << info.working_frame.name() << '\t' << info.tcp_frame.name();
}

void printVector(std::string_view field, const Eigen::VectorXd& values)
{
  std::cout << field;
  for (Eigen::Index index = 0; index < values.size(); ++index)
    std::cout << '\t' << values[index];
  std::cout << '\n';
}

void printProgram(const tp::CompositeInstruction& program)
{
  std::cout << "composite\t" << program.getProfile();
  printFrames(program.getManipulatorInfo());
  std::cout << '\t' << static_cast<int>(program.getOrder()) << '\t' << program.size() << '\n';

  for (const auto& instruction : program)
  {
    if (instruction.isCompositeInstruction())
    {
      printProgram(instruction.as<tp::CompositeInstruction>());
      continue;
    }
    if (!instruction.isMoveInstruction())
      throw std::runtime_error("Expected a composite or move instruction");

    const auto& move = instruction.as<tp::MoveInstructionPoly>();
    const auto& waypoint = move.getWaypoint();
    if (!waypoint.isStateWaypoint())
      throw std::runtime_error("Expected a state waypoint");

    const auto& state = waypoint.as<tp::StateWaypointPoly>();
    std::cout << "move\t" << move.getProfile() << '\t' << move.getPathProfile();
    printFrames(move.getManipulatorInfo());
    std::cout << '\t' << static_cast<int>(move.getMoveType()) << "\njoints";
    for (const auto& joint : state.getJointIds())
      std::cout << '\t' << joint.name();
    std::cout << '\n';
    printVector("position", state.getPosition());
    printVector("velocity", state.getVelocity());
    printVector("acceleration", state.getAcceleration());
    printVector("effort", state.getEffort());
    std::cout << "time\t" << state.getTime() << '\n';
  }
}

tp::CompositeInstruction makeFixture()
{
  const tc::ManipulatorInfo frames("fixture_arm", tc::LinkId("fixture_world"), tc::LinkId("fixture_tcp"));
  const std::vector<tc::JointId> joints{ tc::JointId("fixture_shoulder"), tc::JointId("fixture_base") };
  const auto move = [&](double shoulder_rad, double base_rad, double time_s) {
    const tp::StateWaypoint state(joints, { shoulder_rad, base_rad }, { 0.25, -0.125 }, { -0.5, 0.125 }, time_s);
    return tp::InstructionPoly(tp::MoveInstruction(
        tp::StateWaypointPoly(state), tp::MoveInstructionType::FREESPACE, "CPP_MOVE", "CPP_PATH", frames));
  };

  tp::CompositeInstruction turn("CPP_TURN", frames);
  turn.push_back(move(0.5, 0.125, 0.75));

  tp::CompositeInstruction program("CPP_ROOT", frames);
  program.push_back(move(0.125, -0.25, 0.0));
  program.push_back(tp::InstructionPoly(turn));
  program.push_back(move(-0.125, -0.5, 1.5));
  return program;
}

template <typename Archive>
void readProgram(const char* path)
{
  std::ifstream input(path, std::ios::binary);
  if (!input)
    throw std::ios_base::failure("Could not open input archive");
  tp::CompositeInstruction program;
  Archive archive(input);
  archive(cereal::make_nvp("archive_type", program));
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  printProgram(program);
}

template <typename Archive>
void writeFixture(const char* path)
{
  std::ofstream output(path, std::ios::binary);
  if (!output)
    throw std::ios_base::failure("Could not open output archive");
  const auto program = makeFixture();
  {
    Archive archive(output);
    archive(cereal::make_nvp("archive_type", program));
  }
  output.close();
  if (!output)
    throw std::ios_base::failure("Could not write output archive");
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc != 4)
  {
    std::cerr << "Usage: native_serialization_consumer <read|write> <xml|binary> <archive>\n";
    return 2;
  }
  try
  {
    const std::string_view operation(argv[1]);
    const std::string_view format(argv[2]);
    if (operation == "read" && format == "xml")
      readProgram<cereal::XMLInputArchive>(argv[3]);
    else if (operation == "read" && format == "binary")
      readProgram<cereal::BinaryInputArchive>(argv[3]);
    else if (operation == "write" && format == "xml")
      writeFixture<cereal::XMLOutputArchive>(argv[3]);
    else if (operation == "write" && format == "binary")
      writeFixture<cereal::BinaryOutputArchive>(argv[3]);
    else
      throw std::invalid_argument("Expected read or write and xml or binary");
  }
  catch (const std::exception& error)
  {
    std::cerr << argv[3] << ": " << error.what() << '\n';
    return 1;
  }
}
