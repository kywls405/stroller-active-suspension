import { SessionDetailPage } from "../../../src/components/SessionDetailPage";

export default async function Page({ params }: { params: Promise<{ id: string }> }) {
  const { id } = await params;
  return <SessionDetailPage id={Number(id)} />;
}

