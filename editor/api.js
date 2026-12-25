// The token arrives in the address after `#`, which browsers never send anywhere.
const token = location.hash.slice(1);

export async function call(action, body = {}) {
  let response;
  try {
    response = await fetch("/api/" + action, { method: "POST", body: JSON.stringify({ ...body, token }) });
  } catch {
    throw new Error("Julia is not responding. It may have been closed; save your work with Save as.");
  }
  const answer = await response.json();
  if (!response.ok) throw Object.assign(new Error(answer.error), { status: response.status });
  return answer;
}

export const sayGoodbye = () => navigator.sendBeacon("/api/bye", JSON.stringify({ token }));
