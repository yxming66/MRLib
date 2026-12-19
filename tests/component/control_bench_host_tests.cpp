#include <cassert>
#include "bench.hpp"

using namespace bench;
using mr::component::parameter::Operation;
using Link = mr::link::BasicInstance<2>;
namespace {
uint32_t now = 0;
bool Pipe(const uint8_t* p, uint16_t n, void* peer) {
  auto& receiver = *static_cast<Link*>(peer);
  return receiver.PushBytes(p, 3) == MRLINK_OK && receiver.PushBytes(p+3, n-3) == MRLINK_OK;
}
}
int main() {
  Link board, pc;
  uint8_t br[256], bt[70], pr[256], pt[70];
  MrLink_Config_t config{64, true, 0, 0};
  assert(board.Init(&config, br, sizeof br, bt, sizeof bt) == MRLINK_OK);
  assert(pc.Init(&config, pr, sizeof pr, pt, sizeof pt) == MRLINK_OK);
  pc.SetWriter(Pipe, &board);
  assert(pc.OnLatest<Reply>() == MRLINK_OK && pc.OnLatest<Record>() == MRLINK_OK);
  Bench bench;
  assert(bench.Init() && bench.Bind(board, []{ return now; }));
  Request write{19, 0, Operation::Replace, {2, 0, 0, 1000}};
  assert(pc.Publish(write) && pc.Publish(write) && board.Dispatch() == MRLINK_OK);
  assert(bench.busy() == 1);
  float output = 0;
  assert(bench.Step(++now, true, 1, 0, output) && output == 2);
  assert(!bench.Service(board));  // TX 尚未接入，回执必须保留。
  board.SetWriter(Pipe, &pc);
  assert(bench.Service(board) && bench.Service(board) && pc.Dispatch() == MRLINK_OK);
  Reply reply;
  Record record;
  assert(pc.CopyLatest(&reply) && reply.id == 19 && reply.result == Result::Applied);
  assert(reply.version == 1 && reply.value.kp == 2);
  assert(pc.CopyLatest(&record) && record.timestamp_ms == now && record.value.output == 2);
  assert(record.value.parameter_version == reply.version);
  write.expected_version = 1;
  write.value = {4, 0, 0, 500};
  assert(pc.Publish(write) && board.Dispatch() == MRLINK_OK);
  assert(bench.Step(++now, true, 1, 0, output) && output == 2);
  assert(bench.Service(board) && pc.Dispatch() == MRLINK_OK && pc.CopyLatest(&reply));
  assert(reply.result == Result::ReadOnly && reply.version == 1 && reply.value.kp == 2);
}
